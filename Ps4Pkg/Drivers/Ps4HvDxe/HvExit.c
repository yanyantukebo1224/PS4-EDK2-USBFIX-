/** @file
  Ps4HvDxe host-side #VMEXIT handling in C.

  Runs on the host (identity page tables of its own, interrupts off, no
  firmware services).  The driver is a DXE_RUNTIME_DRIVER so this code stays
  resident after ExitBootServices; it must not use absolute addresses that
  SetVirtualAddressMap would relocate (no function-pointer tables, no
  pointer-valued globals) and must not call any library that touches boot
  or runtime services.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Base.h>
#include "HvDisk.h"
#include "HvTpm.h"
#include <Library/BaseMemoryLib.h>
#include "HvFan.h"

#define V_EXITCODE   0x070
#define V_EXITINFO1  0x078
#define V_EXITINFO2  0x080
#define V_NRIP       0x0C8
#define V_INSN_LEN   0x0D0
#define V_INSN       0x0D1
#define V_RIP        0x578
#define V_RSP        0x5D8
#define V_RAX        0x5F8

#define LAPIC        0xFEE00000ULL

// GPR frame pushed by Hv.nasm after #VMEXIT (lowest address first)
typedef struct {
  UINT64  R15, R14, R13, R12, R11, R10, R9, R8, Rdi, Rsi, Rbp, Rbx, Rdx, Rcx;
} HV_GPRS;

STATIC volatile UINT32  mIcrHigh;
STATIC UINT32           mSipis;
extern UINT64           mHvApicPte;   // set before launch (Ps4HvDxe.c)
extern UINT64           mHvApTable;   // AP table (Ps4HvDxe.c / Hv.nasm HvApMain)
extern UINT64           mHvTrampVec;
extern UINT64           mHvXhcPage;
extern UINT64           mHvXhcPte;
extern UINT32           mHvGuestAps;  // APs the OS will start (7, or 6 with the I/O core)   // xHCI #1 register page: every access exits (HvXhcAccess)
STATIC UINT32           mApsStarted;
UINT32                  mHvApLate;
extern UINT32           mHvBspId;     // the host's BSP APIC ID (Ps4HvDxe.c), 0 except after a warm reset from an AP    // APs HvStartAps did not see arrive (Ps4HvDxe.c)

/**
  Forward an INIT / start-up IPI aimed at a parked AP to that AP's host
  instead of the hardware.  Returns TRUE when the IPI was consumed.
**/
STATIC
BOOLEAN
HvRouteIpi (
  UINT32  Dest,
  UINT32  Shorthand,
  UINT32  Mode,
  UINT32  Vec
  )
{
  UINT32  Id, First, Last;
  BOOLEAN Any = FALSE;

  if ((mHvApTable == 0) || ((Mode == 6) && (Vec == mHvTrampVec))) {
    return FALSE;                 // our own start-up of the APs, not the OS's
  }

  if (Shorthand == 3) {           // all excluding self
    First = 0;
    Last  = 7;
  } else if (Shorthand == 0) {
    First = Last = Dest;
  } else {
    return FALSE;
  }

  for (Id = First; (Id <= Last) && (Id < 8); Id++) {
    if (Id == mHvBspId) {
      continue;                   // ourselves: no AP entry
    }

    volatile UINT32  *State = (volatile UINT32 *)(UINTN)(mHvApTable + Id * 32 + 24);
    volatile UINT32  *Mbox  = State + 1;

    if ((*State == 0) && ((mHvApLate & (1U << Id)) != 0)) {
      // Started by HvStartAps but not arrived yet (seen after a warm reset):
      // an INIT forwarded to the hardware now would reset it half-way into
      // the host, after which the OS's SIPI lands in a mailbox nobody reads
      // and the OS waits for that CPU forever.  Give it up to a second.
      UINT64  T0 = HvTsc ();

      while ((*State == 0) && (HvTsc () - T0 < gHvTscPerSec)) {
        __asm__ __volatile__ ("pause");
      }

      mHvApLate &= ~(1U << Id);
      HvPuts ((*State == 0) ? "PS4HV AP never arrived, IPI to the hardware: " : "PS4HV late AP caught: ");
      HvPutHex (Id, 2);
      HvPutc ('\n');
    }

    if (*State == 0) {
      continue;                   // not under the host: let the hardware have it
    }

    Any = TRUE;
    if ((Mode == 6) && (*State == 1) && (*Mbox == 0)) {
      *Mbox = 0x100 | Vec;        // start the guest at Vec << 12
      mApsStarted++;
    }
  }

  return Any;
}

// HvPutc / HvPuts / HvPutHex: HvStat.c (ring-buffered UART output)

/** register slot for a ModRM/REX register number **/
STATIC
UINT64 *
HvReg (
  UINT8    *Vmcb,
  HV_GPRS  *G,
  UINTN    N
  )
{
  switch (N) {
    case 0:  return (UINT64 *)(Vmcb + V_RAX);
    case 1:  return &G->Rcx;
    case 2:  return &G->Rdx;
    case 3:  return &G->Rbx;
    case 4:  return (UINT64 *)(Vmcb + V_RSP);
    case 5:  return &G->Rbp;
    case 6:  return &G->Rsi;
    case 7:  return &G->Rdi;
    case 8:  return &G->R8;
    case 9:  return &G->R9;
    case 10: return &G->R10;
    case 11: return &G->R11;
    case 12: return &G->R12;
    case 13: return &G->R13;
    case 14: return &G->R14;
    default: return &G->R15;
  }
}

/**
  Emulate one 32-bit access to the local APIC page that faulted in the
  nested page tables.  Decodes MOV r/m32,r32 (89), MOV r32,r/m32 (8B) and
  MOV r/m32,imm32 (C7 /0) with optional REX; the memory operand is the
  faulting address, so only the instruction length matters for ModRM.
**/
UINT32        mHvArmed;
STATIC UINTN  mHvBugDumps;
STATIC UINT64 mHvBugRip[8];

STATIC UINT64 HvGva (UINT64 Cr3, UINT64 Va);


/** 8-bit register operand: without REX, 4..7 are AH/CH/DH/BH **/
STATIC
UINT8 *
HvReg8 (
  UINT8    *Vmcb,
  HV_GPRS  *G,
  UINTN    N,
  BOOLEAN  Rex
  )
{
  if (!Rex && (N >= 4) && (N <= 7)) {
    return (UINT8 *)HvReg (Vmcb, G, N - 4) + 1;
  }

  return (UINT8 *)HvReg (Vmcb, G, N);
}

/**
  Emulate one access to the trapped xHCI register page.  Handles the MOV
  forms compilers use for MMIO: 88/89/8A/8B, C6/C7 /0, 0F B6/B7 (MOVZX),
  with 66 / REX prefixes and any ModRM/SIB/displacement.
**/
STATIC
BOOLEAN
HvXhcAccess (
  UINT8    *Vmcb,
  HV_GPRS  *G,
  UINT64   Gpa
  )
{
  UINT8            *I   = Vmcb + V_INSN;
  UINT8            Len  = Vmcb[V_INSN_LEN];
  UINTN            P    = 0;
  UINT8            Rex  = 0;
  BOOLEAN          O16  = FALSE;
  UINT8            Op, Op2 = 0, ModRm, Mod, Rm;
  UINTN            Reg, Size;
  BOOLEAN          Load, Zx = FALSE;
  UINT64           V = 0;
  UINT32           Off = (UINT32)(Gpa & 0xFFF);
  volatile UINT8   *M  = (volatile UINT8 *)(UINTN)Gpa;
  BOOLEAN          Nvme = (Gpa >= HV_NVME_GPA) && (Gpa < HV_NVME_GPA + HV_NVME_SIZE);   // no memory behind it
  BOOLEAN          Tpm  = (Gpa >= HV_TPM_CRB_GPA) && (Gpa < HV_TPM_CRB_GPA + HV_TPM_CRB_SIZE);
  UINT8            Alu  = 0;                     // ALU opcode on the TPM registers

  while ((P < Len) && ((I[P] == 0x66) || (I[P] == 0x67) || (I[P] == 0x2E) || (I[P] == 0x3E) ||
                       (I[P] == 0x26) || (I[P] == 0x36) || (I[P] == 0x64) || (I[P] == 0x65))) {
    if (I[P] == 0x66) {
      O16 = TRUE;
    }
    P++;
  }

  {
    BOOLEAN  RepPfx = FALSE;
    UINTN    Q = 0;

    while ((Q < Len) && ((I[Q] == 0xF3) || (I[Q] == 0x66))) {
      if (I[Q] == 0xF3) RepPfx = TRUE;
      if (I[Q] == 0x66) O16 = TRUE;
      Q++;
    }
    if ((Q < Len) && ((I[Q] & 0xF0) == 0x40)) {
      Rex = I[Q++];
    }
    if ((Q < Len) && ((I[Q] == 0xA4) || (I[Q] == 0xA5))) {
      if (Nvme) {
        goto Bad;
      }

      // (REP) MOVS between the register page and RAM: copy element by element
      UINTN   Sz  = (I[Q] == 0xA4) ? 1 : ((Rex & 8) ? 8 : (O16 ? 2 : 4));
      UINT64  Cr3 = *(UINT64 *)(Vmcb + 0x550);
      UINT64  Cnt = RepPfx ? G->Rcx : 1;
      UINT64  N;

      for (N = 0; N < Cnt; N++) {
        UINT64  S = HvGva (Cr3, G->Rsi), D = HvGva (Cr3, G->Rdi);
        if ((S == (UINT64)-1) || (D == (UINT64)-1)) {
          HvPuts ("PS4HV XHC movs: unmapped\n");
          return FALSE;
        }
        if (Tpm) {
          // the CRB registers have no memory behind them (HvTpm.c)
          UINT64  V = 0;

          if ((S >= HV_TPM_CRB_GPA) && (S < HV_TPM_CRB_GPA + HV_TPM_CRB_SIZE)) {
            V = HvTpmMmioRead ((UINT32)(S - HV_TPM_CRB_GPA), Sz);
          } else {
            CopyMem (&V, (VOID *)(UINTN)S, Sz);
          }

          if ((D >= HV_TPM_CRB_GPA) && (D < HV_TPM_CRB_GPA + HV_TPM_CRB_SIZE)) {
            HvTpmMmioWrite ((UINT32)(D - HV_TPM_CRB_GPA), Sz, V);
          } else {
            CopyMem ((VOID *)(UINTN)D, &V, Sz);
          }

          G->Rsi += Sz;
          G->Rdi += Sz;
          continue;
        }

        switch (Sz) {
          case 1:  *(volatile UINT8 *)(UINTN)D  = *(volatile UINT8 *)(UINTN)S;  break;
          case 2:  *(volatile UINT16 *)(UINTN)D = *(volatile UINT16 *)(UINTN)S; break;
          case 4:  *(volatile UINT32 *)(UINTN)D = *(volatile UINT32 *)(UINTN)S; break;
          default: *(volatile UINT64 *)(UINTN)D = *(volatile UINT64 *)(UINTN)S; break;
        }
        G->Rsi += Sz;
        G->Rdi += Sz;
      }
      if (RepPfx) {
        G->Rcx = 0;
      }
      *(UINT64 *)(Vmcb + V_RIP) += Q + 1;
      return TRUE;
    }
    Rex = 0;
    O16 = FALSE;
  }

  if ((P < Len) && ((I[P] & 0xF0) == 0x40)) {
    Rex = I[P++];
  }

  if (P >= Len) {
    return FALSE;
  }

  Op = I[P++];
  if (Op == 0x0F) {
    Op2 = I[P++];
  }

  switch (Op) {
    case 0x88: Load = FALSE; Size = 1; break;
    case 0x8A: Load = TRUE;  Size = 1; break;
    case 0xC6: Load = FALSE; Size = 1; break;
    case 0x89:
    case 0x8B:
    case 0xC7:
      Load = (Op == 0x8B);
      Size = (Rex & 8) ? 8 : (O16 ? 2 : 4);
      break;
    // compares and tests on the firmware TPM's CRB registers (Windows tpm.sys
    // polls them with "cmp [reg+disp], reg" and the like): read, set flags
    case 0x39:
    case 0x3B:
    case 0x85:
    case 0x81:
    case 0x83:
    case 0xF7:
    case 0x0B:                                   // or/and/xor reg, [mem]
    case 0x23:
    case 0x33:
    case 0x38:                                   // byte forms
    case 0x3A:
    case 0x84:
    case 0x80:
    case 0xF6:
      if (!Tpm) {
        goto Bad;
      }

      Alu  = Op;
      Load = TRUE;
      Size = ((Op == 0x38) || (Op == 0x3A) || (Op == 0x84) || (Op == 0x80) || (Op == 0xF6)) ? 1 : ((Rex & 8) ? 8 : (O16 ? 2 : 4));
      break;
    case 0x0F:
      if ((Op2 != 0xB6) && (Op2 != 0xB7)) {
        goto Bad;
      }
      Load = TRUE;
      Zx   = TRUE;
      Size = (Op2 == 0xB6) ? 1 : 2;
      break;
    default:
      goto Bad;
  }

  ModRm = I[P++];
  Mod   = ModRm >> 6;
  Rm    = ModRm & 7;
  Reg   = ((ModRm >> 3) & 7) | ((Rex & 4) ? 8 : 0);
  if ((Mod != 3) && (Rm == 4)) {
    P++;                                         // SIB
    if ((Mod == 0) && ((I[P - 1] & 7) == 5)) {
      P += 4;                                    // SIB base none: disp32
    }
  }
  if (Mod == 1) {
    P += 1;
  } else if (Mod == 2) {
    P += 4;
  } else if ((Mod == 0) && (Rm == 5)) {
    P += 4;
  }

  if (Alu != 0) {
    UINT64  A, B, R, Mask, Fl;
    UINTN   Bits = Size * 8;
    UINT8   Lo;

    BOOLEAN  Group1 = (Alu == 0x81) || (Alu == 0x83) || (Alu == 0x80);
    BOOLEAN  WriteBack = Group1 && ((Reg & 7) != 7);  // /7 is CMP

    // Windows clears CRB_CTRL_CANCEL with AND dword ptr [rax+8], 0.
    // CRB writes are DWORD only. Accept OR /1 and AND /4, not arithmetic.
    if ((WriteBack && ((Size != 4) || (Mod == 3) ||
                       (((Reg & 7) != 1) && ((Reg & 7) != 4)) ||
                       (P + ((Alu == 0x83) ? 1 : 4) > Len))) ||
        (((Alu == 0xF7) || (Alu == 0xF6)) && ((Reg & 7) != 0)))
    {
      goto Bad;
    }

    V    = HvTpmMmioRead ((UINT32)(Gpa - HV_TPM_CRB_GPA), Size);
    Mask = (Bits == 64) ? MAX_UINT64 : ((1ULL << Bits) - 1);
    if ((Alu == 0x83) || (Alu == 0x80) || (Alu == 0xF6)) {
      B  = (UINT64)(INT64)(INT8)I[P];
      P += 1;
    } else if (Size == 1) {
      B = *HvReg8 (Vmcb, G, Reg, Rex != 0);
    } else if ((Alu == 0x81) || (Alu == 0xF7)) {
      B  = (Size == 2) ? (UINT64)(I[P] | ((UINT32)I[P + 1] << 8))
                       : (UINT64)(INT64)(INT32)(I[P] | ((UINT32)I[P + 1] << 8) | ((UINT32)I[P + 2] << 16) | ((UINT32)I[P + 3] << 24));
      P += (Size == 2) ? 2 : 4;
    } else {
      B = *HvReg (Vmcb, G, Reg);
    }

    A = V & Mask;
    B &= Mask;
    if ((Alu == 0x3B) || (Alu == 0x3A)) {        // cmp reg, [mem]
      R = A;
      A = *HvReg (Vmcb, G, Reg) & Mask;
      B = R;
    }

    Fl = *(UINT64 *)(Vmcb + 0x570) & ~(UINT64)(BIT0 | BIT2 | BIT4 | BIT6 | BIT7 | BIT11);
    if (WriteBack) {
      R = ((Reg & 7) == 4) ? (A & B) : (A | B);
      HvTpmMmioWrite ((UINT32)(Gpa - HV_TPM_CRB_GPA), Size, R);
    } else if ((Alu == 0x85) || (Alu == 0xF7) || (Alu == 0x84) || (Alu == 0xF6)) {   // test: CF = OF = 0
      R = A & B;
    } else if ((Alu == 0x0B) || (Alu == 0x23) || (Alu == 0x33)) {         // reg op= [mem]
      R = (Alu == 0x0B) ? (A | B) : ((Alu == 0x23) ? (A & B) : (A ^ B));
      if (Size == 4) {
        *HvReg (Vmcb, G, Reg) = R;               // 32-bit result zero-extends
      } else if (Size == 2) {
        *(UINT16 *)HvReg (Vmcb, G, Reg) = (UINT16)R;
      } else {
        *HvReg (Vmcb, G, Reg) = R;
      }
    } else {                                     // cmp: flags of A - B
      R = (A - B) & Mask;
      if (A < B) {
        Fl |= BIT0;
      }

      if (((A ^ B ^ R) >> 4) & 1) {
        Fl |= BIT4;
      }

      if (((((A ^ B) & (A ^ R)) >> (Bits - 1)) & 1) != 0) {
        Fl |= BIT11;
      }
    }

    if (R == 0) {
      Fl |= BIT6;
    }

    if ((((R) >> (Bits - 1)) & 1) != 0) {
      Fl |= BIT7;
    }

    Lo = (UINT8)R;
    Lo ^= Lo >> 4;
    Lo ^= Lo >> 2;
    Lo ^= Lo >> 1;
    if ((Lo & 1) == 0) {
      Fl |= BIT2;                                // even parity of the low byte
    }

    *(UINT64 *)(Vmcb + 0x570)  = Fl;
    *(UINT64 *)(Vmcb + V_RIP) += P;
    return TRUE;
  }

  if (Load) {
    if (Nvme) {
      V = HvNvmeMmioRead ((UINT32)(Gpa - HV_NVME_GPA), Size);
    } else if (Tpm) {
      V = HvTpmMmioRead ((UINT32)(Gpa - HV_TPM_CRB_GPA), Size);
    } else {
      switch (Size) {
        case 1:  V = *(volatile UINT8 *)M;  break;
        case 2:  V = *(volatile UINT16 *)M; break;
        case 4:  V = *(volatile UINT32 *)M; break;
        default: V = *(volatile UINT64 *)M; break;
      }

      if (Off == 0x10) {
        V &= ~1ULL;                              // HCCPARAMS1.AC64 = 0: Aeolia DMA is 31-bit
      }
    }

    if (Zx) {
      UINTN  DSize = (Rex & 8) ? 8 : (O16 ? 2 : 4);
      if (DSize == 2) {
        *(UINT16 *)HvReg (Vmcb, G, Reg) = (UINT16)V;
      } else {
        *HvReg (Vmcb, G, Reg) = V;               // 32-bit dest zero-extends
      }
    } else if (Size == 1) {
      *HvReg8 (Vmcb, G, Reg, Rex != 0) = (UINT8)V;
    } else if (Size == 2) {
      *(UINT16 *)HvReg (Vmcb, G, Reg) = (UINT16)V;
    } else {
      *HvReg (Vmcb, G, Reg) = V;                 // 32-bit load zero-extends
    }
  } else {
    if (Op == 0xC6) {
      V = I[P];
      P += 1;
    } else if (Op == 0xC7) {
      if (Size == 2) {
        V = I[P] | ((UINT32)I[P + 1] << 8);
        P += 2;
      } else {
        V = I[P] | ((UINT32)I[P + 1] << 8) | ((UINT32)I[P + 2] << 16) | ((UINT32)I[P + 3] << 24);
        if ((Size == 8) && (V & 0x80000000)) {
          V |= 0xFFFFFFFF00000000ULL;
        }
        P += 4;
      }
    } else if (Size == 1) {
      V = *HvReg8 (Vmcb, G, Reg, Rex != 0);
    } else {
      V = *HvReg (Vmcb, G, Reg);
    }

    if (Nvme) {
      HvNvmeMmioWrite ((UINT32)(Gpa - HV_NVME_GPA), Size, V);
    } else if (Tpm) {
      HvTpmMmioWrite ((UINT32)(Gpa - HV_TPM_CRB_GPA), Size, V);
    } else {
      switch (Size) {
        case 1:  *(volatile UINT8 *)M  = (UINT8)V;  break;
        case 2:  *(volatile UINT16 *)M = (UINT16)V; break;
        case 4:  *(volatile UINT32 *)M = (UINT32)V; break;
        default: *(volatile UINT64 *)M = V;         break;
      }

      //
      // Performance: only HCCPARAMS1 (read at initialisation) and the ERDP
      // write need us.  While the controller runs (USBCMD.RS), map the page
      // read-only, so reads (USBSTS, IMAN, ... ~800/s) no longer exit;
      // a reset or stop makes it not present again for the next
      // initialisation's HCCPARAMS1 read.
      //
      if ((mHvXhcPte != 0) && (Size >= 4) && (Off == *(volatile UINT8 *)(UINTN)(Gpa & ~0xFFFULL))) {   // USBCMD
        UINT64  Pte = (((V & 3) == 1) ? 5 : 4) | (Gpa & ~0xFFFULL);   // RS and no HCRST: present, read-only

        if (*(volatile UINT64 *)(UINTN)mHvXhcPte != Pte) {
          *(volatile UINT64 *)(UINTN)mHvXhcPte = Pte;
          Vmcb[0x5C] = 1;
        }
      }
    }
  }

  *(UINT64 *)(Vmcb + V_RIP) += P;
  return TRUE;

Bad:
  HvPuts (Tpm ? "PS4HV TPM unsupported insn " : "PS4HV XHC unsupported insn ");
  HvPutHex (*(UINT64 *)I, 16);
  HvPuts (" gpa ");
  HvPutHex (Gpa, 16);
  HvPutc ('\n');
  return FALSE;
}

STATIC
BOOLEAN
HvApicAccess (
  UINT8    *Vmcb,
  HV_GPRS  *G
  )
{
  UINT64  Gpa = *(UINT64 *)(Vmcb + V_EXITINFO2);
  UINT8   *I  = Vmcb + V_INSN;
  UINT8   Len;

#ifdef PS4_HV_QEMU
  // KVM's nested SVM has no decode assists: fetch the instruction bytes
  // through the guest's page tables (long mode, CS base 0)
  // (and reports the faulting GPA page-aligned: the offset comes from the
  // memory operand)
  if ((*(UINT64 *)(Vmcb + 0x548) & BIT5) != 0) {
    UINT64  Rip = *(UINT64 *)(Vmcb + V_RIP);
    UINTN   K;

    for (K = 0; K < 15; K++) {
      UINT64  Pa = HvGva (*(UINT64 *)(Vmcb + 0x550), Rip + K);

      if (Pa == (UINT64)-1) {
        break;
      }

      I[K] = *(volatile UINT8 *)(UINTN)Pa;
    }

    Vmcb[V_INSN_LEN] = (UINT8)K;
    if ((Gpa & 0xFFF) == 0) {
      UINTN   Q = 0;
      UINT8   Rx = 0, Mo, Md, R;
      UINT64  Ea = 0;

      while ((Q < K) && ((I[Q] == 0x66) || (I[Q] == 0x67) || (I[Q] == 0xF3) || (I[Q] == 0x2E) || (I[Q] == 0x3E))) {
        Q++;
      }

      if ((Q < K) && ((I[Q] & 0xF0) == 0x40)) {
        Rx = I[Q++];
      }

      Q += (I[Q] == 0x0F) ? 2 : 1;               // opcode
      Mo = I[Q++];
      Md = Mo >> 6;
      R  = Mo & 7;
      if (R == 4) {                              // SIB
        UINT8  Sib = I[Q++];
        UINTN  Idx = ((Sib >> 3) & 7) | ((Rx & 2) ? 8 : 0);

        if (!((Md == 0) && ((Sib & 7) == 5))) {
          Ea = *HvReg (Vmcb, G, (Sib & 7) | ((Rx & 1) ? 8 : 0));
        }

        if (Idx != 4) {
          Ea += *HvReg (Vmcb, G, Idx) << (Sib >> 6);
        }

        if ((Md == 0) && ((Sib & 7) == 5)) {
          Ea += (INT64)(INT32)(I[Q] | (I[Q + 1] << 8) | (I[Q + 2] << 16) | ((UINT32)I[Q + 3] << 24));
        }
      } else if (!((Md == 0) && (R == 5))) {
        Ea = *HvReg (Vmcb, G, R | ((Rx & 1) ? 8 : 0));
      }

      if (Md == 1) {
        Ea += (INT64)(INT8)I[Q];
      } else if (Md == 2) {
        Ea += (INT64)(INT32)(I[Q] | (I[Q + 1] << 8) | (I[Q + 2] << 16) | ((UINT32)I[Q + 3] << 24));
      }

      Gpa |= Ea & 0xFFF;
    }
  }
#endif

  Len = Vmcb[V_INSN_LEN];
  UINTN   P   = 0;
  UINT8   Rex = 0;
  UINT8   Op, ModRm, Mod, Rm;
  UINTN   Reg;
  UINT32  Off = (UINT32)(Gpa & 0xFFF);
  volatile UINT32  *Apic = (volatile UINT32 *)(UINTN)(LAPIC + Off);
  UINT32  Val;

  BOOLEAN  Xhc = (((Gpa & ~0xFFFULL) == mHvXhcPage) && (mHvXhcPage != 0)) ||
                 ((gHvDisk.Present != 0) && (Gpa >= HV_NVME_GPA) && (Gpa < HV_NVME_GPA + HV_NVME_SIZE)) ||
                 ((gHvTpm != NULL) && (Gpa >= HV_TPM_CRB_GPA) && (Gpa < HV_TPM_CRB_GPA + HV_TPM_CRB_SIZE));

  if (((Gpa & ~0xFFFULL) != LAPIC) && !Xhc) {
    return FALSE;
  }

  if (Xhc) {
    return HvXhcAccess (Vmcb, G, Gpa);
  }

  if ((Len > 0) && ((I[P] & 0xF0) == 0x40)) {
    Rex = I[P++];
  }

  if (P >= Len) {
    return FALSE;
  }

  Op = I[P++];
  if ((Op != 0x89) && (Op != 0x8B) && (Op != 0xC7)) {
    HvPuts ("PS4HV NPF unsupported insn ");
    HvPutHex (*(UINT64 *)I, 16);
    HvPuts (" gpa ");
    HvPutHex (Gpa, 16);
    HvPutc ('\n');
    return FALSE;
  }

  ModRm = I[P++];
  Mod   = ModRm >> 6;
  Rm    = ModRm & 7;
  Reg   = ((ModRm >> 3) & 7) | ((Rex & 4) ? 8 : 0);
  if ((Mod != 3) && (Rm == 4)) {
    P++;                                         // SIB
    if ((Mod == 0) && ((I[P - 1] & 7) == 5)) {
      P += 4;                                    // SIB base none: disp32 (e.g. mov $imm, abs32)
    }
  }

  if (Mod == 1) {
    P += 1;
  } else if (Mod == 2) {
    P += 4;
  } else if ((Mod == 0) && (Rm == 5)) {
    P += 4;                                      // RIP-relative disp32
  }

  if (Op == 0x8B) {
    *HvReg (Vmcb, G, Reg) = *Apic;               // 32-bit load zero-extends
  } else {
    if (Op == 0xC7) {
      Val = I[P] | ((UINT32)I[P + 1] << 8) | ((UINT32)I[P + 2] << 16) | ((UINT32)I[P + 3] << 24);
      P  += 4;
    } else {
      Val = (UINT32)*HvReg (Vmcb, G, Reg);
    }

    if (Off == 0x310) {
      mIcrHigh = Val;
    }

    if (Off == 0x300) {
      UINT32  Mode = (Val >> 8) & 7;

      if (Mode == 6) {
        mSipis++;
      }

      if ((Mode == 5) || (Mode == 6)) {          // INIT / Start-up
        HvPuts ("PS4HV ICR ");
        HvPuts (Mode == 5 ? "INIT" : "SIPI");
        HvPuts (" dest ");
        HvPutHex (mIcrHigh >> 24, 2);
        HvPuts (" shorthand ");
        HvPutHex ((Val >> 18) & 3, 1);
        HvPuts (" vec ");
        HvPutHex (Val & 0xFF, 2);
        HvPutc ('\n');
      }
    }

    if ((Off == 0x300) && ((((Val >> 8) & 7) == 5) || (((Val >> 8) & 7) == 6)) &&
        HvRouteIpi (mIcrHigh >> 24, (Val >> 18) & 3, (Val >> 8) & 7, Val & 0xFF))
    {
      // consumed: the AP is ours
    } else {
      *Apic = Val;
    }

    //
    // Performance: once the OS has sent a start-up IPI to all 7 APs (two
    // SIPIs each per the MP spec), give the APIC page back as writable so
    // EOI/ICR writes no longer exit.
    //
    if ((Off == 0x300) && (mApsStarted >= mHvGuestAps) && (mHvApicPte != 0)) {
      *(volatile UINT64 *)(UINTN)mHvApicPte |= 2;
      Vmcb[0x5C] = 1;                            // flush guest TLB on next VMRUN
      HvPuts ("PS4HV APs started, APIC page untrapped\n");
      mHvApicPte = 0;
    }
  }

  *(UINT64 *)(Vmcb + V_RIP) += P;
  return TRUE;
}

/**
  C part of the #VMEXIT dispatcher; returns TRUE when handled.
**/
/** guest virtual -> physical through the guest's 4-level page tables **/
STATIC
UINT64
HvGva (
  UINT64  Cr3,
  UINT64  Va
  )
{
  UINT64  E = Cr3;
  UINTN   L;

  for (L = 0; L < 4; L++) {
    UINTN  Sh = 39 - L * 9;

    E = *(volatile UINT64 *)(UINTN)((E & 0x000FFFFFFFFFF000ULL) + ((Va >> Sh) & 0x1FF) * 8);
    if ((E & 1) == 0) {
      return (UINT64)-1;
    }

    if ((L > 0) && (L < 3) && ((E & 0x80) != 0)) {   // 1 GiB / 2 MiB page
      UINT64  M = (1ULL << Sh) - 1;
      return (E & 0x000FFFFFFFFFF000ULL & ~M) | (Va & M);
    }
  }

  return (E & 0x000FFFFFFFFFF000ULL) | (Va & 0xFFF);
}

/**
  Windows reboots after a bugcheck through EFI ResetSystem on the same
  thread stack as KeBugCheckEx; dump that stack (stop code + parameters).
**/
STATIC
VOID
HvDumpBugcheck (
  UINT8  *Vmcb
  )
{
  UINT64  Cr3 = *(UINT64 *)(Vmcb + 0x550);
  UINT64  Rsp = *(UINT64 *)(Vmcb + V_RSP);
  UINTN   I;

  HvPuts ("PS4HV RESET rip ");
  HvPutHex (*(UINT64 *)(Vmcb + V_RIP), 16);
  HvPuts (" rsp ");
  HvPutHex (Rsp, 16);
  HvPutc ('\n');
  for (I = 0; I < 0x1800; I += 8) {
    UINT64  Pa = HvGva (Cr3, Rsp + I);
    UINT64  V;

    if (Pa == (UINT64)-1) {
      HvPuts ("PS4HV stack end\n");
      return;
    }

    V = *(volatile UINT64 *)(UINTN)Pa;
    if (V != 0) {
      HvPuts ("S ");
      HvPutHex (I, 4);
      HvPutc (' ');
      HvPutHex (V, 16);
      HvPutc ('\n');
    }
  }
}

UINT64
EFIAPI
HvExitC (
  UINT8    *Vmcb,
  HV_GPRS  *G
  )
{
  HvFanTick ();
  gHvLastExit[(*(volatile UINT32 *)(UINTN)(LAPIC + 0x20) >> 24) & 7] =
    0x80000000U | (UINT32)*(UINT64 *)(Vmcb + V_EXITCODE);                // for HvLeave's report (HvStat.c)
  if (*(UINT64 *)(Vmcb + V_EXITCODE) == 0x18) {    // MOV CR8, reg
    UINT64  V = *HvReg (Vmcb, G, (UINTN)(*(UINT64 *)(Vmcb + V_EXITINFO1) & 0xF)) & 0xF;

    __asm__ __volatile__ ("mov %0, %%cr8" : : "r" (V) : "memory");
    *(UINT64 *)(Vmcb + V_RIP) = *(UINT64 *)(Vmcb + V_NRIP);
    if ((V == 15) && mHvArmed && (mHvBugDumps < 8)) {
      UINT64  Cr3 = *(UINT64 *)(Vmcb + 0x550);
      UINT64  Rsp = *(UINT64 *)(Vmcb + V_RSP);
      UINTN   I;

      for (I = 0; I < 0x400; I += 8) {           // KeBugCheckEx frame nearby?
        UINT64  Pa = HvGva (Cr3, Rsp + I);
        if (Pa == (UINT64)-1) {
          break;
        }
        if (*(volatile UINT64 *)(UINTN)Pa == 0x1A) {
          UINT64  Rip = *(UINT64 *)(Vmcb + V_RIP);
          UINTN   K;

          for (K = 0; (K < mHvBugDumps) && (mHvBugRip[K] != Rip); K++) {
          }
          if (K < mHvBugDumps) {
            break;                               // already dumped from this site
          }
          mHvBugRip[mHvBugDumps++] = Rip;
          HvUartFlush ();                        // bugcheck under way: the dump must get out
          HvDumpBugcheck (Vmcb);
          break;
        }
      }
    }

    return TRUE;
  }

  if (*(UINT64 *)(Vmcb + V_EXITCODE) == 0x81) {    // VMMCALL
    // Guest log: RAX = 'PS4L', RCX = string (guest virtual), RDX = length.
    // Lets guest drivers (ps4gbe) write to the console UART.
    UINT64  Cr3 = *(UINT64 *)(Vmcb + 0x550);
    UINT64  Va  = G->Rcx;
    UINTN   N   = (UINTN)MIN (G->Rdx, 512);
    UINTN   I;

    if ((*(UINT64 *)(Vmcb + V_RAX) & 0xFFFFFFFF) == 0x4C345350) {
      for (I = 0; I < N; I++) {
        UINT64  Pa = HvGva (Cr3, Va + I);
        CHAR8   C;

        if (Pa == (UINT64)-1) {
          break;
        }

        C = *(volatile CHAR8 *)(UINTN)Pa;
        if (C == 0) {
          break;
        }

        HvPutc (C);
      }

      *(UINT64 *)(Vmcb + V_RAX) = 0;
    } else if ((*(UINT64 *)(Vmcb + V_RAX) & 0xFFFFFFFF) == 0x54345350) {
      // 'PS4T': the APU temperature the fan loop last read (degrees C), for the GPU driver's Task Manager
      // reading; -1 while there is none yet.
      UINTN  T = HvFanTemperature ();

      *(UINT64 *)(Vmcb + V_RAX) = (T != 0) ? (UINT64)T : (UINT64)-1;
    } else if ((*(UINT64 *)(Vmcb + V_RAX) & 0xFFFFFFFF) == 0x48345350) {
      // 'PS4H': the HDMI cable events and bridge bring-ups since the launch, 16 bits each:
      // plugged, unplugged << 16, bring-ups done << 32, failed << 48
      UINTN  Plugs, Unplugs, Done, Failed;

      HvFanHdmiCounters (&Plugs, &Unplugs, &Done, &Failed);
      *(UINT64 *)(Vmcb + V_RAX) = (Plugs & 0xFFFF) | ((UINT64)(Unplugs & 0xFFFF) << 16) |
                                  ((UINT64)(Done & 0xFFFF) << 32) | ((UINT64)(Failed & 0x7FFF) << 48);
    } else {
      *(UINT64 *)(Vmcb + V_RAX) = (UINT64)-1;
    }

    *(UINT64 *)(Vmcb + V_RIP) += 3;
    return TRUE;
  }

  if (*(UINT64 *)(Vmcb + V_EXITCODE) == 0x72) {    // 'PSBK' from ResetSystem
    HvUartFlush ();                              // a reset follows: everything out, synchronously
    HvDumpBugcheck (Vmcb);
    *(UINT64 *)(Vmcb + V_RIP) += 2;
    return TRUE;
  }

  if (*(UINT64 *)(Vmcb + V_EXITCODE) == 0x61) {    // NMI (intercepted on every CPU: HvLeave's way in, HvStat.c)
    // The NMI is still pending: open GIF for an instant, it runs through the
    // host IDT (vector 2 = iretq) and is gone.  A further one that arrives
    // from here on is latched and exits again.
    __asm__ __volatile__ (".byte 0x0F, 0x01, 0xDC; nop; .byte 0x0F, 0x01, 0xDD" : : : "memory");   // stgi; clgi
    HvSpinCheck ();                              // a warm reset is leaving: this CPU halts here and does not return
    if ((gHvDiskNmi == 0) || !HvNvmeNmi ()) {
      *(UINT64 *)(Vmcb + 0x0A8) = 0x80000202;    // EVENTINJ: NMI, to the guest whose it is
    }

    return TRUE;
  }

  if (*(UINT64 *)(Vmcb + V_EXITCODE) == 0x63) {    // INIT: only HvLeave sends one to a CPU in the guest
    // The INIT stays pending while GIF is clear.  Halt with GIF set (HvSpinCheck while a warm reset is
    // leaving, HvHalt otherwise): the INIT then resets this core and it waits for the next firmware.
    HvSpinCheck ();
    __asm__ __volatile__ ("cli\n\tstgi\n1:\n\thlt\n\tjmp 1b" ::: "memory");
  }

  if (*(UINT64 *)(Vmcb + V_EXITCODE) == 0x400) {   // #NPF
    if ((mHvApicPte == 0) && ((*(UINT64 *)(Vmcb + 0x080) & ~0xFFFULL) == LAPIC)) {
      // the APIC page was untrapped on another CPU: this one still has the
      // read-only entry in its TLB (no flush on every VMRUN any more)
      Vmcb[0x5C] = 1;
    }

    return HvApicAccess (Vmcb, G);
  }

  return FALSE;
}
