/** @file
  Ps4HvDxe: a watchdog for xHCI #1's interrupts (00:14.7, BAR0).

  The guest drives the controller in MSI mode, but the message it set up is
  never sent by the function itself: on Aeolia and Belize the glue (00:14.4)
  sends it on the rising edge of the interrupter's pending line, and Baikal's
  glue is not set up at all (Ps4HvDxe.c).  A missed edge leaves Interrupt
  Pending (IMAN.IP) set with nobody told; on Baikal no message is ever sent.
  The OS's USB stack then waits for events that are already in the ring:
  a USB stick goes away in the middle of Windows Setup, or the boot stops
  right after the loader.

  From the tail of every exit (any CPU; under Windows every IRQL change
  exits, so this runs many times a millisecond while the OS is busy and at
  every clock tick when it is idle): when the interrupter is enabled and IP
  has stayed set for longer than an interrupt takes to be taken, send the
  guest's own MSI vector as an IPI, as the virtual NVMe controller does for
  its completions.  An extra interrupt costs the guest one look at an event
  ring with nothing new in it.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include "HvDisk.h"

#define LAPIC  0xFEE00000ULL

extern UINT64  mHvXhcPage;                     // xHCI #1's BAR0 (Ps4HvDxe.c), 0: none

volatile UINT64  *gHvXhcMsi;                   // HvXhcMsi in the running blob (Hv.nasm): data << 32 | address

STATIC volatile UINT32  mLock;
STATIC UINT64           mNext;                 // next look (TSC)
STATIC UINT64           mSince;                // IP first seen set at this look, 0: clear
STATIC BOOLEAN          mKicked;               // one MSI already sent for the current IP assertion
STATIC UINT32           mIman;                 // offset of interrupter 0's IMAN from BAR0, 0: not read yet
STATIC UINT32           mDiagCount;             // detailed kick diagnostics emitted (first eight only)
UINT64                  gHvXhcKicks;           // interrupts sent by the watchdog

/**
  Send the guest's xHCI MSI as an IPI, preserving its delivery and
  destination modes.  The CPU running this watchdog need not be the target.
**/
STATIC
BOOLEAN
HvXhcMsiValid (
  IN UINT32  Addr,
  IN UINT32  Data
  )
{
  UINT32  Dest = (Addr >> 12) & 0xFF;
  UINT32  Vec  = Data & 0xFF;

  return ((Addr & 0xFFF00000U) == 0xFEE00000U) &&
         ((Addr & 0x00000FF3U) == 0) &&          // reserved address bits must be zero
         (Vec >= 0x10) &&
         (((Data >> 8) & 6) == 0) &&             // fixed or lowest-priority delivery only
         ((((Data >> 8) & 7) != 1) || ((Addr & BIT2) != 0)) && // lowest priority requires logical destination
         (((Addr & BIT2) == 0) || (Dest != 0));
}

/**
  Deliver the guest's xHCI MSI as a fixed, edge-triggered IPI.
  The caller validates the message and clears IMAN.IP immediately before
  this operation, matching the xHC's MSI behavior on working platforms.
**/
STATIC
VOID
Kick (
  IN UINT32  Addr,
  IN UINT32  Data
  )
{
  volatile UINT32  *Apic         = (volatile UINT32 *)(UINTN)LAPIC;
  UINT32           Vec           = Data & 0xFF;
  UINT32           Dest          = (Addr >> 12) & 0xFF;
  UINT32           DeliveryMode  = (Data >> 8) & 7;
  UINT32           Logical       = ((Addr & BIT2) != 0) ? BIT11 : 0;
  UINT32           Icr2;
  UINTN            Spin;

  if (!HvXhcMsiValid (Addr, Data)) {
    return;
  }

  for (Spin = 0; (Spin < 100000) && ((Apic[0x300 / 4] & BIT12) != 0); Spin++) {
  }

  // Preserve the MSI's destination mode and delivery mode, as WinFour does.
  // The destination register belongs to this CPU: restore it after the send.
  Icr2            = Apic[0x310 / 4];
  Apic[0x310 / 4] = Dest << 24;
  Apic[0x300 / 4] = Vec | (DeliveryMode << 8) | Logical | BIT14;

  for (Spin = 0; (Spin < 100000) && ((Apic[0x300 / 4] & BIT12) != 0); Spin++) {
  }

  Apic[0x310 / 4] = Icr2;
}

/**
  From HvExitTail.  Looks every 100 us at most; after IP has remained set
  for 1 ms, emulates one MSI and clears IP before delivering its vector.
**/
VOID
HvXhcWatch (
  VOID
  )
{
  UINT64           Now;
  UINT64           Msi;
  UINT32           Rts;
  UINT32           CapLength;
  UINT32           Usbcmd;
  UINT32           Iman;
  UINT32           Addr;
  UINT32           Data;
  UINT32           Vec;
  UINT32           Isr;
  UINT32           Irr;
  UINT32           Tpr;
  UINT32           Ppr;
  UINT32           ApicId;
  UINT64           Erdp;
  STATIC UINT64    LastErdp;
  volatile UINT32  *ImanReg;
  volatile UINT32  *Apic = (volatile UINT32 *)(UINTN)LAPIC;

  if ((mHvXhcPage == 0) || (gHvXhcMsi == NULL) || (gHvTscPerSec == 0)) {
    return;
  }

  Now = HvTsc ();
  if (Now < mNext) {
    return;
  }

  if (__sync_lock_test_and_set (&mLock, 1) != 0) {
    return;                                    // another CPU is looking
  }

  mNext = Now + gHvTscPerSec / 10000;
  Msi   = *gHvXhcMsi;
  if (Msi == 0) {
    mSince  = 0;
    mKicked = FALSE;
    __sync_lock_release (&mLock);
    return;                                    // the OS has not set up the message yet
  }

  Addr = (UINT32)Msi;
  Data = (UINT32)(Msi >> 32);
  if (!HvXhcMsiValid (Addr, Data)) {
    mSince  = 0;
    mKicked = FALSE;
    __sync_lock_release (&mLock);
    return;
  }

  CapLength = *(volatile UINT8 *)(UINTN)mHvXhcPage;
  if ((CapLength < 0x20) || (CapLength > 0xFC) || ((CapLength & 3) != 0)) {
    mSince  = 0;
    mKicked = FALSE;
    __sync_lock_release (&mLock);
    return;
  }

  Usbcmd = *(volatile UINT32 *)(UINTN)(mHvXhcPage + CapLength);
  if ((Usbcmd == 0xFFFFFFFF) || ((Usbcmd & 5) != 5)) {  // controller running and global interrupts enabled
    mSince  = 0;
    mKicked = FALSE;
    __sync_lock_release (&mLock);
    return;
  }

  if (mIman == 0) {
    Rts = *(volatile UINT32 *)(UINTN)(mHvXhcPage + 0x18) & ~0x1FU;  // RTSOFF
    // Baikal exposes a 4 MiB BAR0.  Reject an invalid runtime-register offset
    // instead of probing beyond the xHCI register window.
    if ((Rts == 0) || (Rts > 0x3FFFC0U)) {
      mSince  = 0;
      mKicked = FALSE;
      __sync_lock_release (&mLock);
      return;
    }

    mIman = Rts + 0x20;                         // interrupter 0 IMAN
  }

  ImanReg = (volatile UINT32 *)(UINTN)(mHvXhcPage + mIman);
  Iman    = *ImanReg;
  if ((Iman == 0xFFFFFFFF) || ((Iman & BIT1) == 0)) { // gone, or IP cleared
    mSince  = 0;
    mKicked = FALSE;                         // a new IP assertion may be delivered
  } else if ((Iman & BIT0) == 0) {             // IP set, but this interrupter is disabled
    mSince  = 0;
    mKicked = FALSE;
  } else if (mKicked) {
    // The current IP assertion has already generated an MSI.  Do not flood
    // the guest while its ISR is delayed; wait until hardware/guest clears IP.
    mSince = 0;
  } else if (mSince == 0) {
    mSince = Now;
  } else if (Now - mSince >= gHvTscPerSec / 1000) {
    // The xHC clears IP when it emits an MSI.  Baikal's glue never emits it,
    // so emulate that ordering: clear IP before injecting the guest's vector.
    // Do not clear IP if the local APIC is still accepting a previous IPI.
    if ((Apic[0x300 / 4] & BIT12) != 0) {
      __sync_lock_release (&mLock);
      return;
    }

    *ImanReg = (Iman & BIT1) | BIT0;             // IMAN.IP is RW1C; preserve IE
    (VOID)*ImanReg;                              // flush the posted MMIO write
    __sync_synchronize ();

    // Capture whether Windows is actually consuming the event ring, and
    // whether the target vector is pending/in service at the local APIC.
    // This is deliberately diagnostic-only: it does not change the guest's
    // ERDP, APIC state, or interrupt delivery.
    Erdp = *(volatile UINT64 *)(UINTN)(mHvXhcPage + mIman + 0x18);  // ERDP
    Vec  = Data & 0xFF;
    Isr  = Apic[0x100 / 4 + (Vec >> 5)];
    Irr  = Apic[0x200 / 4 + (Vec >> 5)];
    Tpr    = Apic[0x080 / 4];
    Ppr    = Apic[0x0A0 / 4];
    ApicId = Apic[0x020 / 4] >> 24;
    if (mDiagCount++ < 8) {
      HvPuts ("PS4HV xhci: kick vec="); HvPutHex (Vec, 2);
      HvPuts (" dst="); HvPutHex ((Addr >> 12) & 0xFF, 2);
      HvPuts (" iman="); HvPutHex (Iman, 8);
      HvPuts (" erdp="); HvPutHex (Erdp, 16);
      HvPuts (" prev="); HvPutHex (LastErdp, 16);
      HvPuts (" cpu="); HvPutHex (ApicId, 2);
      HvPuts (" tpr/ppr="); HvPutHex (Tpr, 2); HvPutc ('/'); HvPutHex (Ppr, 2);
      HvPuts (" isr/irr="); HvPutHex (Isr, 8); HvPutc ('/'); HvPutHex (Irr, 8);
      HvPutc ('\n');
    }
    LastErdp = Erdp;
    gHvXhcKicks++;
    Kick (Addr, Data);
    mKicked = TRUE;                             // one kick per IP assertion; wait for IP to clear
    mSince  = 0;
  }

  __sync_lock_release (&mLock);
}
