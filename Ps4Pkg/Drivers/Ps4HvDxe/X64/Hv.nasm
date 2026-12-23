;------------------------------------------------------------------------------
; Ps4HvDxe host blob (position independent, copied to reserved memory).
;
; Minimal AMD SVM hypervisor: the BSP is turned into a guest of itself and
; keeps running the boot exactly where it was.  Only CPUID (ARAT in
; Fn0000_0006 EAX, hide SVM), EFER/VM_CR/VM_HSAVE_PA accesses, the SVM
; instructions and shutdown are intercepted.  No NPT, no I/O or interrupt
; intercepts: memory, interrupts and timers stay native.
;------------------------------------------------------------------------------
    DEFAULT REL
    SECTION .text


; VMCB offsets
%define V_EXITCODE  0x070
%define V_EXITINFO1 0x078
%define V_EVENTINJ  0x0A8
%define V_TLBCTL    0x05C
%define CLEAN_ALL   0xFFF            ; I/O-MSRPM..AVIC: all twelve defined bits
%define V_CLEAN     0x0C0
%define V_NRIP      0x0C8
%define V_EFER      0x4D0
%define V_RFLAGS    0x570
%define V_RIP       0x578
%define V_RSP       0x5D8
%define V_RAX       0x5F8

; Ctx: +0 vmcb pa, +8 host stack top, +16 host cr3, +24 host gdtr, +40 host idtr

; frame offsets after the guest GPR pushes
%define F_R15  0
%define F_RDI  64
%define F_RSI  72
%define F_RBX  88
%define F_RDX  96
%define F_RCX  104
%define F_VMCB 112
%define F_TSC  120                          ; per-CPU scratch above the VMCB slot: TSC at #VMEXIT
%define F_CPU  128                          ; ... and this CPU's local APIC ID

; Call the C function whose address is in [rel %1] (if any), MS ABI, any
; stack alignment.  Clobbers the volatile registers.
%macro CALLC 1
    mov     rax, [rel %1]
    test    rax, rax
    jz      %%skip
    push    rbx
    mov     rbx, rsp
    and     rsp, -16
    sub     rsp, 32
    call    rax
    mov     rsp, rbx
    pop     rbx
%%skip:
%endmacro

global ASM_PFX(HvBlobStart)
global ASM_PFX(HvBlobEnd)
global ASM_PFX(HvEnter)
global ASM_PFX(HvHalt)
global ASM_PFX(HvGhostMask)
global ASM_PFX(HvCf8)
global ASM_PFX(HvGlueMsi)
global ASM_PFX(HvXhcMsi)
global ASM_PFX(HvXhcMsiOff)
global ASM_PFX(HvXhcPmOff)
global ASM_PFX(HvUart)
global ASM_PFX(HvNoClass)
global ASM_PFX(HvBar147)
global ASM_PFX(HvBar14)
global ASM_PFX(HvBar14Mask)
global ASM_PFX(HvBar14Probe)
global ASM_PFX(HvExitCPtr)
global ASM_PFX(HvNvmeCfgPtr)
global ASM_PFX(HvRtcPtr)
global ASM_PFX(HvArmPtr)
global ASM_PFX(HvApMain)
global ASM_PFX(HvTailPtr)
global ASM_PFX(HvPutcPtr)
global ASM_PFX(HvFlushPtr)
global ASM_PFX(HvLeavePtr)
global ASM_PFX(HvIoCorePtr)
global ASM_PFX(HvIoCoreId)
global ASM_PFX(HvCfgLog)
global ASM_PFX(HvIoCoreIdtr)
global ASM_PFX(HvNmiIret)

ASM_PFX(HvBlobStart):

;------------------------------------------------------------------------------
; UINT64 EFIAPI HvEnter (HV_CTX *Ctx)   -- returns 0 in the guest
;------------------------------------------------------------------------------
ASM_PFX(HvEnter):
    push    rbx
    push    rbp
    push    rdi
    push    rsi
    push    r12
    push    r13
    push    r14
    push    r15
    pushfq
    mov     rbx, rcx
    mov     rax, [rbx]
    lea     rdx, [HvGuestResume]
    mov     [rax + V_RIP], rdx
    mov     [rax + V_RSP], rsp
    pushfq
    pop     rdx
    mov     [rax + V_RFLAGS], rdx
    mov     qword [rax + V_RAX], 0
    vmsave                                  ; FS/GS/TR/LDTR/KernelGsBase/STAR.. -> VMCB
    cli
    mov     rsp, [rbx + 8]
    lgdt    [rbx + 24]
    lidt    [rbx + 40]
    mov     rcx, [rbx + 16]
    mov     cr3, rcx
    push    qword [rbx]                     ; [rsp] = vmcb
    mov     eax, 0xFEE00020
    mov     eax, [rax]
    shr     eax, 24
    mov     [rsp + 16], rax                 ; F_CPU slot (F_CPU - F_VMCB)
HvLoopFirst:                                ; first VMRUN of this VMCB: nothing is cached
    mov     rax, [rsp]
    mov     dword [rax + V_CLEAN], 0
HvLoop:
    mov     rax, [rsp]
    vmrun
    ; #VMEXIT: guest GPRs except RAX/RSP are live
    push    rcx
    push    rdx
    push    rbx
    push    rbp
    push    rsi
    push    rdi
    push    r8
    push    r9
    push    r10
    push    r11
    push    r12
    push    r13
    push    r14
    push    r15
    rdtsc
    shl     rdx, 32
    or      rax, rdx
    mov     [rsp + F_TSC], rax
    mov     rsi, [rsp + F_VMCB]
    mov     byte [rsi + V_TLBCTL], 0        ; TLB_CONTROL is never cleared by the CPU: without this
                                            ; every VMRUN flushed the whole TLB (handlers set it again when needed)
    mov     dword [rsi + V_CLEAN], CLEAN_ALL ; VMCB clean bits: the handlers change only RIP/RSP/RAX/RFLAGS/
                                            ; EVENTINJ/TLB_CONTROL (never cached); EFER writes clear CRx (.efer_w)
    mov     rax, [rsi + V_EXITCODE]
    cmp     rax, 0x72
    je      .cpuid
    cmp     rax, 0x7C
    je      .msr
    cmp     rax, 0x7B
    je      .io
    cmp     rax, 0x81                       ; VMMCALL: guest log (HvExit.c)
    je      .cexit
    cmp     rax, 0x80
    jb      .cexit
    cmp     rax, 0x86
    jbe     .ud
.cexit:                                     ; C handler (HvExit.c): rcx = VMCB, rdx = GPR frame
    mov     rax, [rel ASM_PFX(HvExitCPtr)]
    test    rax, rax
    jz      .bad
    mov     rcx, rsi
    mov     rdx, rsp
    sub     rsp, 40                         ; shadow space, 16-byte aligned call
    call    rax
    add     rsp, 40
    mov     rsi, [rsp + F_VMCB]
    test    rax, rax
    jnz     .resume_guest
.bad:
    CALLC   ASM_PFX(HvFlushPtr)             ; halting: ring out, synchronous from here
    lea     rdi, [MsgBad]
    call    Puts
    mov     rax, [rsi + V_EXITCODE]
    mov     ecx, 8
    call    PutHex
    lea     rdi, [MsgRip]
    call    Puts
    mov     rax, [rsi + V_RIP]
    mov     ecx, 16
    call    PutHex
    lea     rdi, [MsgInfo]
    call    Puts
    mov     rax, [rsi + V_EXITINFO1]
    mov     ecx, 16
    call    PutHex
    lea     rdi, [MsgInfo2]
    call    Puts
    mov     rax, [rsi + 0x080]              ; EXITINFO2 (#NPF: the guest physical address)
    mov     ecx, 16
    call    PutHex
    mov     al, 10
    call    Putc
    jmp     ASM_PFX(HvHalt)

.cpuid:
    mov     eax, [rsi + V_RAX]
    mov     ecx, [rsp + F_RCX]
    mov     r8d, eax
    cmp     eax, 0x4B425350                 ; 'PSBK': firmware reset hook -> C dump
    je      .cexit
    cmp     eax, 0x54585350                 ; 'PSXT': warm-reset trampoline -> leave SVM
    je      .leave
    cmp     eax, 0x43345350                 ; 'PS4C': guest console, ECX = up to 4 bytes, EDX = count
    jne     .cpuid_real
    mov     r9d, [rsp + F_RCX]
    mov     r10d, [rsp + F_RDX]
    and     r10d, 7
.pc_loop:
    test    r10d, r10d
    jz      .next
    mov     eax, r9d
    call    Putc
    shr     r9d, 8
    dec     r10d
    cmp     r10d, 4
    ja      .next
    jmp     .pc_loop
.leave:
    ; The warm-reset trampoline switched to identity page tables and asks us
    ; to get out of the way: continue right after its CPUID as a plain CPU.
    CALLC   ASM_PFX(HvLeavePtr)             ; other CPUs spinning in the host: halt with GIF set
    CALLC   ASM_PFX(HvFlushPtr)
    lea     rdi, [MsgLeave]
    call    Puts
    mov     rax, [rsi + V_RIP]
    add     rax, 2
    mov     rbx, [rsi + 0x550]              ; guest CR3 (identity tables)
    mov     rcx, [rsi + V_RSP]
    mov     r8,  [rsp + 56]
    mov     r9,  [rsp + 48]
    mov     r10, [rsp + 40]
    cli
    stgi                                    ; #VMEXIT left GIF clear
    mov     r11, rax
    mov     r12, rcx
    mov     ecx, 0xC0000080
    rdmsr
    btr     eax, 12                         ; EFER.SVME off
    wrmsr
    ; This CPU is the boot processor of what comes next: APIC_BASE.BSP on.
    ; (HvStartAps cleared it on the CPU the host was launched on, see there.)
    mov     ecx, 0x1B
    rdmsr
    bts     eax, 8
    wrmsr
    mov     cr3, rbx
    mov     rsp, r12
    jmp     r11
.cpuid_real:
    cpuid
    cmp     r8d, 6
    jne     .c1
    or      eax, 4                          ; ARAT: the LAPIC timer keeps running
    ; No effective frequency interface (ECX bit 0, APERF/MPERF) for the guest.
    ; Windows 10 19044 scales each CPU's utility by the average performance
    ; it derives from those counters and divides by it: on this machine that
    ; average came out 0 and the kernel died with a divide error in its
    ; processor power management (bugcheck 0x1E C0000094 at ntoskrnl+0x3231B6,
    ; three times on 2026-12-05, under load, no driver on the stack).  Without
    ; the bit it takes the path it takes in every virtual machine.
    and     ecx, ~1
.c1:
    cmp     r8d, 0x80000001
    jne     .c2
    and     ecx, ~4                         ; hide SVM from the guest
.c2:
    mov     [rsi + V_RAX], rax
    mov     [rsp + F_RBX], rbx
    mov     [rsp + F_RCX], rcx
    mov     [rsp + F_RDX], rdx
    jmp     .next

.msr:
    mov     ecx, [rsp + F_RCX]
    mov     r9, [rsi + V_EXITINFO1]         ; 0 = rdmsr, 1 = wrmsr
    cmp     ecx, 0xC0000080
    jne     .msr_svm
    test    r9, r9
    jnz     .efer_w
    mov     rax, [rsi + V_EFER]
    and     rax, ~0x1000                    ; guest never sees EFER.SVME
    mov     rdx, rax
    shr     rdx, 32
    mov     eax, eax
    mov     [rsi + V_RAX], rax
    mov     [rsp + F_RDX], rdx
    jmp     .next
.efer_w:
    mov     eax, [rsi + V_RAX]
    mov     edx, [rsp + F_RDX]
    shl     rdx, 32
    or      rax, rdx
    or      rax, 0x1000                     ; VMRUN needs guest EFER.SVME
    mov     [rsi + V_EFER], rax
    and     dword [rsi + V_CLEAN], ~0x20    ; CRx (CR0/3/4, EFER) changed
    jmp     .next
.msr_svm:                                   ; VM_CR / VM_HSAVE_PA
    test    r9, r9
    jnz     .next                           ; writes ignored
    xor     eax, eax
    cmp     ecx, 0xC0010114
    jne     .m0
    mov     eax, 0x18                       ; VM_CR: SVMDIS | LOCK
.m0:
    mov     [rsi + V_RAX], rax
    mov     qword [rsp + F_RDX], 0
.next:
    mov     rax, [rsi + V_NRIP]
    test    rax, rax
    jnz     .setrip
    mov     rax, [rsi + V_RIP]
    add     rax, 2                          ; CPUID / RDMSR / WRMSR are 2 bytes
.setrip:
    mov     [rsi + V_RIP], rax
    jmp     .resume_guest

;------------------------------------------------------------------------------
; PCI configuration mechanism #1 (CF8/CFC) filter.  Windows gets no MCFG, so
; every config access comes through here:
;  - bus 0 devices in HvGhostMask (Sony southbridge aliases outside 00:14)
;    read as all ones, writes dropped;
;  - 00:14.7 reports class 0C0330 (xHCI) instead of Sony's own class.
;------------------------------------------------------------------------------
.io:
    mov     r9, [rsi + V_EXITINFO1]
    test    r9d, 4                          ; string I/O: not expected
    jnz     .bad
    mov     r10d, r9d
    shr     r10d, 16                        ; port
    mov     r11d, r9d
    shr     r11d, 4
    and     r11d, 7                         ; 1, 2 or 4 bytes
    cmp     r11d, 4
    jne     .io_sz
    mov     r11d, 4
.io_sz:
    ; 0x70..0x73: the MC146818 RTC, answered in C (HvRtc.c; rcx = VMCB,
    ; rdx = GPR frame, r8d = port).  Intercepted only when HvRtcPtr is set.
    mov     eax, r10d
    and     eax, 0xFFFC
    cmp     eax, 0x70
    jne     .io_notrtc
    mov     rax, [rel ASM_PFX(HvRtcPtr)]
    test    rax, rax
    jz      .io_done
    mov     rcx, rsi
    mov     rdx, rsp
    mov     r8d, r10d
    sub     rsp, 40                         ; shadow space, 16-byte aligned call
    call    rax
    add     rsp, 40
    mov     rsi, [rsp + F_VMCB]
    jmp     .io_done
.io_notrtc:
    cmp     r10d, 0xCF8
    jne     .io_data
    ; CONFIG_ADDRESS (32-bit only in practice)
    test    r9d, 1
    jnz     .cf8_in
    mov     eax, [rsi + V_RAX]
    mov     [rel ASM_PFX(HvCf8)], eax
    mov     dx, 0xCF8
    out     dx, eax
    jmp     .io_done
.cf8_in:
    mov     eax, [rel ASM_PFX(HvCf8)]
    mov     [rsi + V_RAX], rax
    jmp     .io_done
.io_data:                                   ; 0xCFC..0xCFF
    mov     r12d, r10d
    sub     r12d, 0xCFC                     ; byte offset
    mov     r13d, [rel ASM_PFX(HvCf8)]
    bt      r13d, 31
    jnc     .io_pass
    mov     eax, r13d
    shr     eax, 16
    test    al, al                          ; bus 0 only
    jnz     .io_pass
    mov     ecx, r13d
    shr     ecx, 11
    and     ecx, 0x1F                       ; device
    ; 00:10.x is the virtual NVMe controller of the image disk: its whole
    ; configuration space is answered in C (rcx = VMCB, rdx = GPR frame,
    ; r8d = CONFIG_ADDRESS)
    cmp     ecx, 0x10
    jne     .io_notnvme
    mov     rax, [rel ASM_PFX(HvNvmeCfgPtr)]
    test    rax, rax
    jz      .io_notnvme
    mov     rcx, rsi
    mov     rdx, rsp
    mov     r8d, r13d
    sub     rsp, 40                         ; shadow space, 16-byte aligned call
    call    rax
    add     rsp, 40
    mov     rsi, [rsp + F_VMCB]
    jmp     .io_done
.io_notnvme:
    mov     eax, [rel ASM_PFX(HvGhostMask)]
    bt      eax, ecx
    jc      .io_ghost
    cmp     ecx, 0x14
    je      .io_dev14
    ; dev 0/1 mix real AMD/GPU functions with Belize aliases: any Sony
    ; (104D) function outside 00:14 is an alias of 14.x -> absent
    mov     eax, r13d
    and     eax, 0xFFFFFF00                 ; same function, register 0
    mov     dx, 0xCF8
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    cmp     ax, 0x104D
    je      .io_ghost
    jmp     .io_pass
.io_dev14:
    mov     eax, r13d
    shr     eax, 8
    and     eax, 7
    cmp     eax, 7                          ; 00:14.7
    jne     .io_other14
    mov     eax, r13d
    and     eax, 0xFC
    cmp     eax, 0x10                       ; BAR0..BAR5: pin to boot values
    jb      .io_nobar
    cmp     eax, 0x28
    jae     .io_nobar
    cmp     eax, 0x18                       ; BAR2..BAR5 (AHCI, xHCI #2): hidden
    jb      .io_bar01
    test    r9d, 1
    jz      .io_done                        ; writes dropped
    xor     eax, eax                        ; reads (and sizing) see an absent BAR
    jmp     .io_in_sel
.io_bar01:
    test    r9d, 1
    jnz     .io_pass                        ; reads pass through
    cmp     r11d, 4
    jne     .io_pass
    cmp     dword [rsi + V_RAX], 0xFFFFFFFF ; sizing probe passes
    je      .io_pass
    sub     eax, 0x10
    lea     rcx, [rel ASM_PFX(HvBar147)]
    mov     eax, [rcx + rax]
    mov     [rsi + V_RAX], eax              ; replace with the boot value
    jmp     .io_pass
.io_other14:
    ; 14.0-14.6 have no Windows driver, but the glue (14.4) raises every
    ; 14.x interrupt and the other functions back the firmware: keep their
    ; decode + bus mastering on, and their BARs never leave the firmware
    ; values - sizing probes are answered from a table, not the hardware.
    mov     ecx, eax                        ; function
    mov     eax, r13d
    and     eax, 0xFC
    cmp     eax, 0x10
    jb      .io_o14cmd
    cmp     eax, 0x28
    jae     .io_o14cmd
    sub     eax, 0x10
    imul    ecx, ecx, 24
    add     eax, ecx                        ; byte index into the 48-entry tables
    lea     rcx, [rel ASM_PFX(HvBar14Probe)]
    test    r9d, 1
    jnz     .io_o14rd
    xor     edx, edx
    cmp     dword [rsi + V_RAX], 0xFFFFFFFF
    sete    dl
    mov     [rcx + rax], edx                ; probe pending for this BAR?
    jmp     .io_done                        ; hardware untouched
.io_o14rd:
    cmp     dword [rcx + rax], 0
    lea     rcx, [rel ASM_PFX(HvBar14)]
    je      .io_o14val
    lea     rcx, [rel ASM_PFX(HvBar14Mask)]
.io_o14val:
    mov     eax, [rcx + rax]
    jmp     .io_in_sel
.io_o14cmd:
    test    r9d, 1
    jnz     .io_pass                        ; reads pass through
    cmp     eax, 0x50                       ; MSI capability header + control
    jne     .io_o14c2
    cmp     ecx, 4                          ; 14.4 = glue: it sends every 14.x MSI
    jne     .io_pass
    ; Like Linux: the glue's own PCI MSI capability stays off (control bit
    ; 0 = dword bit 16) - its MSI block at BAR4 + 0x1C8400 raises the 14.x
    ; interrupts; the capability would send its stale Orbis message instead
    cmp     r12d, 2
    je      .io_o14msiw
    test    r12d, r12d
    jnz     .io_pass
    cmp     r11d, 4
    jne     .io_pass
    and     dword [rsi + V_RAX], ~0x10000
    jmp     .io_pass
.io_o14msiw:
    and     dword [rsi + V_RAX], ~1         ; word/byte write at 0x52
    jmp     .io_pass
.io_o14c2:
    cmp     eax, 0x04
    jne     .io_pass
    test    r12d, r12d
    jnz     .io_pass                        ; status half
    or      dword [rsi + V_RAX], 6          ; MEM + BUS MASTER stay on
    jmp     .io_pass
.io_nobar:
    ; 14.7 power management control (PMCSR, at HvXhcPmOff: 0x44 on Belize,
    ; 0xFC on Baikal): the function stays in D0.  In D3 the HBA behind BAR2 is
    ; as unreachable as with decoding off, whatever the command register says.
    movzx   ecx, byte [rel ASM_PFX(HvXhcPmOff)]
    cmp     eax, ecx
    jne     .io_nopm
    test    r9d, 1
    jnz     .io_pass
    test    r12d, r12d
    jnz     .io_pass
    and     dword [rsi + V_RAX], ~3         ; PowerState = D0
    jmp     .io_pass
.io_nopm:
    cmp     eax, 0x04                       ; 14.7 command: INTx Disable stays set, as
    jne     .io_nobar2                      ; under Linux (traces/iommu-linux.txt: 0546)
    test    r9d, 1
    jnz     .io_pass
    test    r12d, r12d
    jz      .io_cmd0
    cmp     r12d, 1
    jne     .io_pass
    or      dword [rsi + V_RAX], 0x04       ; byte write to 0x05: bit 2 = INTx Disable
    jmp     .io_pass
.io_cmd0:
    ; Memory decode and bus mastering of 00:14.7 never go off: the internal
    ; drive's AHCI HBA sits behind BAR2 of this function, and the host side
    ; reads and writes the image disk through it whatever the guest's xHCI
    ; driver does with "its" device (stop, power down, shutdown).  With
    ; decoding off the HBA's registers read as all ones and a flush at
    ; shutdown was lost.
    or      dword [rsi + V_RAX], 0x06       ; low byte: MEM + BUS MASTER
    cmp     r11d, 1
    je      .io_pass                        ; byte at 0x04 does not touch bit 10
    or      dword [rsi + V_RAX], 0x400
    jmp     .io_pass
.io_nobar2:
    cmp     eax, 0x08                       ; class / revision dword
    jne     .io_pass
    cmp     dword [rel ASM_PFX(HvNoClass)], 0
    jne     .io_pass
    test    r9d, 1
    jz      .io_done                        ; drop writes to class code
    mov     eax, r13d
    mov     dx, 0xCF8
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    and     eax, 0xFF
    or      eax, 0x0C033000                 ; USB xHCI
    jmp     .io_in_sel
.io_ghost:
    test    r9d, 1
    jz      .io_done
    mov     eax, 0xFFFFFFFF
.io_in_sel:                                 ; eax = dword, pick r12 offset/r11 size
    mov     ecx, r12d
    shl     ecx, 3
    shr     eax, cl
    jmp     .io_in_store
.io_pass:
    mov     eax, r13d
    mov     dx, 0xCF8
    out     dx, eax
    mov     edx, r10d
    test    r9d, 1
    jnz     .io_pin
    mov     eax, [rsi + V_RAX]
    cmp     r11d, 1
    je      .po1
    cmp     r11d, 2
    je      .po2
    out     dx, eax
    jmp     .io_wdone
.po1:
    out     dx, al
    jmp     .io_wdone
.po2:
    out     dx, ax
.io_wdone:
    ; log every config write to 00:14.x (what does Windows do to them?)
    mov     eax, r13d
    and     eax, 0x80FFF800
    cmp     eax, 0x8000A000                 ; bus 0, dev 0x14
    jne     .io_nolog
    cmp     dword [rel ASM_PFX(HvCfgLog)], 0 ; hv.cfglog (Setup): off = no UART on this path
    je      .io_nolog
    lea     rdi, [MsgCfgW]
    call    Puts
    mov     eax, r13d
    and     eax, 0x7FC
    add     eax, r12d                       ; fn/reg + byte offset
    mov     ecx, 3
    call    PutHex
    mov     al, '='
    call    Putc
    mov     rax, [rsi + V_RAX]
    lea     ecx, [r11 * 2]                  ; 2/4/8 hex digits
    call    PutHex
    mov     al, 10
    call    Putc
.io_nolog:
    ; a write to the MSI capability (0x50-0x5F) of 00:14.1 (GbE), 14.3 (SD host) or 00:14.7
    ; (xHCI #1): mirror it into the Aeolia glue, which is what actually
    ; routes the function's interrupts.  HvMsiCfg = 0x8000A000 | fn << 8.
    ; 14.7's capability is not at 0x50 on every southbridge (0xE0 on Baikal):
    ; it is wherever HvXhcMsiOff says, its address 4 bytes in.
    mov     eax, r13d
    and     eax, 0x80FFFFFC
    mov     edx, eax
    and     edx, 0xFFFFFF00
    cmp     edx, 0x8000A700
    jne     .msi_other
    and     eax, 0xFC
    movzx   edx, byte [rel ASM_PFX(HvXhcMsiOff)]
    sub     edx, 4                          ; the capability's first register
    sub     eax, edx
    cmp     eax, 0x0C
    ja      .io_done
    mov     eax, 0x8000A700
    jmp     .msi_fn
.msi_other:
    mov     eax, r13d
    and     eax, 0x80FFFFFC
    mov     edx, eax
    and     edx, 0xFFFFF8FF
    sub     edx, 0x8000A050                 ; bus 0, dev 0x14, reg 0x50..0x5C
    cmp     edx, 0x0C
    ja      .io_done
    and     eax, 0xFFFFFF00                 ; 0x8000A?00
    cmp     eax, 0x8000A100                 ; 14.1
    je      .msi_fn
    cmp     eax, 0x8000A300                 ; 14.3 (SD host: Wi-Fi/BT card)
    je      .msi_fn
    cmp     eax, 0x8000A700                 ; 14.7
    jne     .io_done
.msi_fn:
    mov     [rel HvMsiCfg], eax
    cmp     eax, 0x8000A700
    jne     .msi_glue
    ; 14.7 (xHCI #1): track the guest-visible MSI Enable bit separately.
    ; The physical capability is deliberately disabled later in this handler
    ; (the Aeolia glue sends the interrupts), so reading its control register
    ; back here would always report disabled and lose the guest's state.
    ; A 16-bit write starts at cap+2; a 32-bit write starts at cap.
    mov     edx, r13d
    and     edx, 0xFC
    add     edx, r12d                       ; absolute config-space byte offset
    movzx   ecx, byte [rel ASM_PFX(HvXhcMsiOff)]
    sub     ecx, 2                          ; MSI control word (capability + 2)
    cmp     edx, ecx
    je      .msi_xhc_ctrl_low
    sub     ecx, 2                          ; aligned dword containing control[15:0]
    cmp     edx, ecx
    jne     .msi_xhc_check_enable
    bt      qword [rsi + V_RAX], 16         ; dword write: MSI Enable is bit 16
    jnc     .msi_xhc_set_disabled
    jmp     .msi_xhc_set_enabled
.msi_xhc_ctrl_low:
    bt      qword [rsi + V_RAX], 0          ; word/byte write at control low byte
    jnc     .msi_xhc_set_disabled
.msi_xhc_set_enabled:
    mov     dword [rel HvXhcMsiEnabled], 1
    jmp     .msi_xhc_check_enable
.msi_xhc_set_disabled:
    mov     dword [rel HvXhcMsiEnabled], 0
.msi_xhc_check_enable:
    cmp     dword [rel HvXhcMsiEnabled], 0
    je      .msi_xhc_disabled
    ; Read back the address-low and data registers after the guest's write.
    mov     dx, 0xCF8
    movzx   eax, byte [rel ASM_PFX(HvXhcMsiOff)]
    or      eax, 0x8000A700
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    mov     r8d, eax
    mov     dx, 0xCF8
    movzx   eax, byte [rel ASM_PFX(HvXhcMsiOff) + 1]
    or      eax, 0x8000A700
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    shl     rax, 32
    or      rax, r8
    mov     [rel ASM_PFX(HvXhcMsi)], rax
    jmp     .msi_xhc_restore
.msi_xhc_disabled:
    xor     eax, eax
    mov     [rel ASM_PFX(HvXhcMsi)], rax
.msi_xhc_restore:
    mov     eax, [rel ASM_PFX(HvCf8)]
    mov     dx, 0xCF8
    out     dx, eax
.msi_glue:
    mov     r15, [rel ASM_PFX(HvGlueMsi)]
    test    r15, r15
    jz      .io_done
    mov     dx, 0xCF8
    mov     eax, [rel HvMsiCfg]
    or      eax, 0x50
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    bt      eax, 16                         ; MSI enable
    jnc     .io_done
    mov     dx, 0xCF8
    mov     eax, [rel HvMsiCfg]
    or      eax, 0x54
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    mov     r8d, eax                        ; address
    test    r8d, r8d
    jz      .io_done
    mov     dx, 0xCF8
    mov     eax, [rel HvMsiCfg]
    or      eax, 0x5C
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    mov     ecx, eax                        ; data
    ; With AMD-Vi on (Ps4IommuDxe) the glue's MSI is an index into 00:14.4's
    ; interrupt remapping table, exactly as under Linux: put the guest's
    ; destination and vector into entry 24 (Linux' slot for xHCI #1) and
    ; give the glue address FEE00000 / data 24.  Without the IOMMU the
    ; guest's values go to the glue unchanged.
    xor     r14d, r14d                      ; remapping entry written (0 = none)
    mov     r12d, r8d                       ; the guest's own address / data, for the log
    mov     r13d, ecx
    mov     r9, 0xFC000000
    mov     rax, [r9 + 0x18]                ; control
    test    al, 1                           ; IommuEn
    jz      .msi_direct
    mov     r10, [r9]                       ; device table base
    mov     rax, 0x000FFFFFFFFFF000
    and     r10, rax
    mov     r10, [r10 + 0xA4 * 32 + 16]     ; DTE of 00:14.4: interrupt fields
    test    r10b, 1                         ; IV
    jz      .msi_direct
    mov     rax, 0x000FFFFFFFFFFFC0
    and     r10, rax                        ; interrupt table root
    mov     eax, r8d
    shr     eax, 12
    and     eax, 0xFF                       ; destination ID
    bt      r8d, 2                          ; DM = logical (flat): lowest CPU of the set
    jnc     .msi_dest
    bsf     edx, eax
    mov     eax, edx
    jnz     .msi_dest
    xor     eax, eax                        ; empty set: CPU 0
.msi_dest:
    shl     eax, 8                          ; destination = physical APIC ID
    movzx   edx, cl
    shl     edx, 16                         ; vector
    or      eax, edx
    or      eax, 1                          ; RemapEn; fixed delivery, physical mode
    mov     edx, 24                         ; Linux' slots: 23 = GbE, 24 = xHCI #1
    cmp     byte [rel HvMsiCfg + 1], 0xA1
    jne     .msi_irte3
    mov     edx, 23
.msi_irte3:
    cmp     byte [rel HvMsiCfg + 1], 0xA3
    jne     .msi_irte
    mov     edx, 25                         ; ours: 25 = SD host
.msi_irte:
    mov     [r10 + rdx * 4], eax
    mov     r14d, eax
    ; INVALIDATE_INTERRUPT_TABLE for device 00A4
    mov     r11, [r9 + 0x08]
    mov     rax, 0x000FFFFFFFFFF000
    and     r11, rax                        ; command buffer (512 entries)
    mov     rdx, [r9 + 0x2008]              ; tail
    and     edx, 0x1FF0
    mov     rax, 0x50000000000000A4
    mov     [r11 + rdx], rax
    mov     qword [r11 + rdx + 8], 0
    add     edx, 16
    and     edx, 0x1FF0
    mov     [r9 + 0x2008], rdx
    mov     eax, 1000000
.msi_inv:
    pause
    cmp     [r9 + 0x2000], rdx              ; head caught up
    je      .msi_remapped
    dec     eax
    jnz     .msi_inv
.msi_remapped:
    mov     r8d, 0xFEE00000
    mov     ecx, 24
    cmp     byte [rel HvMsiCfg + 1], 0xA1
    jne     .msi_slot3
    mov     ecx, 23
.msi_slot3:
    cmp     byte [rel HvMsiCfg + 1], 0xA3
    jne     .msi_direct
    mov     ecx, 25
.msi_direct:
    ; aeolia_config_msi(func, subfunc 0) - r15 = glue + 0x1C8400
    movzx   r9d, byte [rel HvMsiCfg + 1]
    and     r9d, 7                          ; function (1, 3 or 7)
    and     dword [r15 + 0x00], ~5          ; MSI control: disable
    mov     dword [r15 + 0x08], 0xFFFFFFFF
    mov     eax, r9d
    shl     eax, 4
    add     eax, 0xB7FFFF00
    mov     [r15 + 0x0C + r9 * 4], eax
    mov     [r15 + 0xAC + r9 * 4], r8d      ; address
    mov     dword [r15 + 0xCC + r9 * 4], 0
    mov     eax, ecx
    and     eax, 0xFFE0
    mov     [r15 + 0x8C + r9 * 4], eax      ; data[15:5]
    mov     eax, ecx
    and     eax, 0x1F
    mov     edx, 0x100 + 0xC0               ; data[4:0], fn 7 subfunc 0 (xHCI #1)
    cmp     r9d, 1
    jne     .msi_lo
    mov     edx, 0x100 + 0x10               ; fn 1 subfunc 0 (GbE)
.msi_lo:
    cmp     r9d, 3
    jne     .msi_lo3
    mov     edx, 0x100 + 0x30               ; fn 3 subfunc 0 (SDHCI, Linux sdhci aeolia_probe_slot)
.msi_lo3:
    mov     [r15 + rdx], eax
    mov     [rel HvMsiLo], edx
    or      dword [r15 + 0x4C + r9 * 4], 0x01000001  ; function + subfunc 0 unmasked
    or      dword [r15 + 0x00], 5           ; MSI control: enable
    mov     rax, [rel ASM_PFX(HvArmPtr)]
    test    rax, rax
    jz      .no_arm
    mov     dword [rax], 1                  ; arm the bugcheck catcher (HvExit.c)
.no_arm:
    lea     rdi, [MsgMsi]
    call    Puts
    mov     eax, r8d
    mov     ecx, 8
    call    PutHex
    mov     al, ' '
    call    Putc
    movzx   r9d, byte [rel HvMsiCfg + 1]
    and     r9d, 7
    mov     eax, [r15 + 0x8C + r9 * 4]
    mov     edx, [rel HvMsiLo]
    or      eax, [r15 + rdx]
    mov     ecx, 4
    call    PutHex
    mov     al, ' '
    call    Putc
    mov     eax, r14d                       ; remapping table entry (0: not remapped)
    mov     ecx, 8
    call    PutHex
    mov     al, ' '
    call    Putc
    mov     eax, r12d                       ; what the guest wrote
    mov     ecx, 8
    call    PutHex
    mov     al, ' '
    call    Putc
    mov     eax, r13d
    mov     ecx, 4
    call    PutHex
    mov     al, 10
    call    Putc
    ; Like Linux: 14.7's own MSI stays off in hardware - the glue raises its
    ; interrupts.  The guest keeps believing MSI is enabled.
    mov     dx, 0xCF8
    mov     eax, [rel HvMsiCfg]
    or      eax, 0x50
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    btr     eax, 16
    out     dx, eax
    ; ... INTx Disable set on the function ...
    mov     dx, 0xCF8
    mov     eax, [rel HvMsiCfg]
    or      eax, 0x04
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    and     eax, 0xFFFF                     ; status bits are write-1-to-clear
    bts     eax, 10
    out     dx, eax
    ; ... and the glue's own MSI capability off
    mov     dx, 0xCF8
    mov     eax, 0x8000A450
    out     dx, eax
    mov     dx, 0xCFC
    in      eax, dx
    btr     eax, 16
    out     dx, eax
    mov     eax, [rel ASM_PFX(HvCf8)]
    mov     dx, 0xCF8
    out     dx, eax
    jmp     .io_done
.io_pin:
    xor     eax, eax
    cmp     r11d, 1
    je      .pi1
    cmp     r11d, 2
    je      .pi2
    in      eax, dx
    jmp     .io_in_store
.pi1:
    in      al, dx
    jmp     .io_in_store
.pi2:
    in      ax, dx
.io_in_store:                               ; merge into guest RAX by size
    mov     rcx, [rsi + V_RAX]
    cmp     r11d, 1
    je      .st1
    cmp     r11d, 2
    je      .st2
    mov     eax, eax
    mov     [rsi + V_RAX], rax
    jmp     .io_done
.st1:
    mov     cl, al
    mov     [rsi + V_RAX], rcx
    jmp     .io_done
.st2:
    mov     cx, ax
    mov     [rsi + V_RAX], rcx
.io_done:
    mov     rax, [rsi + 0x080]              ; EXITINFO2 = next RIP
    mov     [rsi + V_RIP], rax
    jmp     .resume_guest

.ud:
    mov     qword [rsi + V_EVENTINJ], 0x80000306   ; #UD, exception, valid

.resume_guest:
    mov     rax, [rel ASM_PFX(HvTailPtr)]   ; HvExitTail (HvStat.c): statistics, UART ring
    test    rax, rax
    jz      .rg
    mov     rcx, [rsp + F_VMCB]
    mov     rdx, [rsp + F_TSC]
    mov     r8,  [rsp + F_CPU]
    sub     rsp, 40
    call    rax
    add     rsp, 40
.rg:
    pop     r15
    pop     r14
    pop     r13
    pop     r12
    pop     r11
    pop     r10
    pop     r9
    pop     r8
    pop     rdi
    pop     rsi
    pop     rbp
    pop     rbx
    pop     rdx
    pop     rcx
    jmp     HvLoop

HvGuestResume:                              ; first guest instruction (BSP)
    popfq
    pop     r15
    pop     r14
    pop     r13
    pop     r12
    pop     rsi
    pop     rdi
    pop     rbp
    pop     rbx
    xor     eax, eax
    ret

;------------------------------------------------------------------------------
; HvApMain: an AP arrives here in long mode from the low trampoline (HvAp.nasm)
; with rbx = AP table.  Entry per APIC id (32 bytes): +0 host stack top,
; +8 VMCB, +16 host save area, +24 state (1 = parked), +28 mailbox
; (0x100 | SIPI vector).  Table + 256: host IDTR.
; The AP enables SVM and waits until the BSP's host forwards the OS's
; start-up IPI, then enters the guest in real mode at vector << 12 - the
; architectural post-SIPI state - under the same intercepts as the BSP.
;------------------------------------------------------------------------------
ASM_PFX(HvApMain):
    mov     eax, 0xFEE00020                ; (DEFAULT REL would make [imm] RIP-relative)
    mov     eax, [rax]
    shr     eax, 24
    and     eax, 7
    shl     rax, 5
    lea     r12, [rbx + rax]
    mov     rsp, [r12]
    lidt    [rbx + 256]
    mov     ecx, 0xC0000080
    rdmsr
    or      eax, 0x1000                     ; EFER.SVME
    wrmsr
    mov     ecx, 0xC0010117                 ; VM_HSAVE_PA
    mov     rax, [r12 + 16]
    mov     rdx, rax
    shr     rdx, 32
    wrmsr
    ; the dedicated I/O core (hv.iocore) never runs a guest: HvIoCoreMain
    mov     eax, 0xFEE00020
    mov     eax, [rax]
    shr     eax, 24
    cmp     eax, [rel ASM_PFX(HvIoCoreId)]
    jne     .park
    cmp     qword [rel ASM_PFX(HvIoCorePtr)], 0
    je      .park
    mov     dword [r12 + 24], 3             ; I/O core
    lidt    [rel ASM_PFX(HvIoCoreIdtr)]     ; NMI returns at once, the rest halts
    mov     ecx, eax
    mov     rax, [rel ASM_PFX(HvIoCorePtr)]
    and     rsp, -16
    sub     rsp, 32
    call    rax
    jmp     ASM_PFX(HvHalt)
.park:
    mov     dword [r12 + 24], 1             ; parked
    lea     rdi, [MsgApPark]
    call    Puts
    mov     eax, 0xFEE00020                ; (DEFAULT REL would make [imm] RIP-relative)
    mov     eax, [rax]
    shr     eax, 24
    mov     ecx, 2
    call    PutHex
    mov     al, 10
    call    Putc
.wait:
    pause
    mov     eax, [r12 + 28]
    test    eax, 0x100
    jz      .wait
    mov     rax, [r12 + 8]                  ; VMCB (state prefilled by C)
    mov     edx, [r12 + 28]
    and     edx, 0xFF
    mov     ecx, edx
    shl     ecx, 8
    mov     [rax + 0x410], cx               ; CS.sel = vector << 8
    shl     rdx, 12
    mov     [rax + 0x418], rdx              ; CS.base = vector << 12
    mov     dword [r12 + 24], 2             ; running
    push    rax
    lea     rdi, [MsgApRun]
    call    Puts
    mov     eax, [r12 + 28]
    mov     ecx, 3
    call    PutHex
    mov     al, 10
    call    Putc
    pop     rax
    xor     ebx, ebx
    xor     ecx, ecx
    xor     edx, edx
    xor     esi, esi
    xor     edi, edi
    xor     ebp, ebp
    xor     r8d, r8d
    xor     r9d, r9d
    xor     r10d, r10d
    xor     r11d, r11d
    xor     r12d, r12d
    xor     r13d, r13d
    xor     r14d, r14d
    xor     r15d, r15d
    push    rax
    mov     eax, 0xFEE00020
    mov     eax, [rax]
    shr     eax, 24
    mov     [rsp + 16], rax                 ; F_CPU slot
    jmp     HvLoopFirst

ASM_PFX(HvNmiIret):                         ; I/O core NMI vector: ignore
    iretq

ASM_PFX(HvHalt):
    ; Park this CPU for good - but with GIF set.  A #VMEXIT leaves GIF clear,
    ; and with GIF clear the core holds INIT pending forever: after a warm
    ; reset (Windows bugcheck) an AP that ran into garbage here was lost to
    ; the next firmware ("Detect CPU count: 7") and the next Windows boot
    ; hung starting it.  With GIF set, the firmware's INIT resets the core.
    cli
    stgi
.hh:
    hlt
    jmp     .hh

; Putc al
Putc:
    cmp     qword [rel ASM_PFX(HvPutcPtr)], 0
    je      .sync
    push    rax
    push    rcx
    push    rdx
    push    r8
    push    r9
    push    r10
    push    r11
    movzx   ecx, al
    CALLC   ASM_PFX(HvPutcPtr)              ; HvPutcAsm (HvStat.c): ring buffer
    pop     r11
    pop     r10
    pop     r9
    pop     r8
    pop     rdx
    pop     rcx
    pop     rax
    ret
.sync:
    push    rdx
    push    rdi
    mov     rdi, [rel ASM_PFX(HvUart)]
.p:
    mov     edx, [rdi + 0x14]
    test    edx, 0x20
    jz      .p
    movzx   edx, al
    mov     [rdi], edx
    pop     rdi
    pop     rdx
    ret

; Puts rdi
Puts:
    mov     al, [rdi]
    test    al, al
    jz      .d
    call    Putc
    inc     rdi
    jmp     Puts
.d: ret

; PutHex rax, ecx digits
PutHex:
    push    rbx
    mov     rbx, rax
    lea     edx, [rcx * 4]
.h:
    sub     edx, 4
    mov     rax, rbx
    push    rcx
    mov     ecx, edx
    shr     rax, cl
    pop     rcx
    and     eax, 0xF
    cmp     al, 10
    jb      .n
    add     al, 'a' - 10
    jmp     .o
.n: add     al, '0'
.o: call    Putc
    test    edx, edx
    jnz     .h
    pop     rbx
    ret

ASM_PFX(HvGhostMask): dd 0
ASM_PFX(HvCf8):       dd 0
HvMsiCfg:             dd 0                   ; 0x8000A000 | fn << 8 of the MSI being mirrored
HvMsiLo:              dd 0                   ; glue data_lo register of that function
ASM_PFX(HvNoClass):   dd 0
ASM_PFX(HvBar147):    times 6 dd 0
ASM_PFX(HvBar14):     times 48 dd 0
ASM_PFX(HvBar14Mask): times 48 dd 0
ASM_PFX(HvBar14Probe): times 48 dd 0
    align 8
ASM_PFX(HvGlueMsi):   dq 0
ASM_PFX(HvXhcMsi):    dq 0                   ; 14.7's MSI as the guest set it: data << 32 | address low
HvXhcMsiEnabled:      dd 0                   ; guest-visible PCI MSI Enable bit (hardware copy stays off)
ASM_PFX(HvXhcMsiOff): db 0x54, 0x5C            ; 14.7's MSI address low and data in config space (Belize; patched)
ASM_PFX(HvXhcPmOff):  db 0x44                  ; 14.7's power control register in config space (Belize; patched)
ASM_PFX(HvUart):      dq 0xD0340000            ; console UART (Ps4SbGetUartBase, patched by Ps4HvDxe)
ASM_PFX(HvExitCPtr):  dq 0
ASM_PFX(HvNvmeCfgPtr): dq 0                   ; HvNvmeCfgIo (HvNvme.c), 0: no image disk
ASM_PFX(HvRtcPtr):     dq 0                   ; HvRtcIo (HvRtc.c), 0: ports 0x70-0x73 not intercepted
ASM_PFX(HvArmPtr):    dq 0
ASM_PFX(HvTailPtr):   dq 0                   ; HvExitTail, 0: no statistics / ring
ASM_PFX(HvPutcPtr):   dq 0                   ; HvPutcAsm, 0: synchronous UART
ASM_PFX(HvFlushPtr):  dq 0                   ; HvUartFlush
ASM_PFX(HvLeavePtr):  dq 0                   ; HvLeave (HvStat.c)
ASM_PFX(HvIoCorePtr): dq 0                   ; HvIoCoreMain, 0: no I/O core
ASM_PFX(HvIoCoreIdtr): dw 0
                      dq 0
ASM_PFX(HvIoCoreId):  dd 0xFF
ASM_PFX(HvCfgLog):    dd 0                   ; hv.cfglog: log config writes to 00:14.x

MsgCfgW: db 'PS4HV cfgW 14.', 0
MsgLeave:  db 'PS4HV: warm reset, leaving SVM', 10, 0
MsgMsi:    db 'PS4HV 14.x MSI -> glue addr/data/irte/guest ', 0
MsgApPark: db 'PS4HV AP parked ', 0
MsgApRun:  db 'PS4HV AP guest start mbox ', 0
MsgBad:  db 13, 10, 'PS4HV unexpected #VMEXIT ', 0
MsgRip:  db ' rip ', 0
MsgInfo: db ' info1 ', 0
MsgInfo2: db ' info2 ', 0

ASM_PFX(HvBlobEnd):
