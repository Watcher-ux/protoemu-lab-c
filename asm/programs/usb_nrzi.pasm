; USB-shaped packet on a differential pair (strategy #10 / N16, plan C3).
; dp and dm both carry the same NRZI-coded data (set both lanes in the engine's
; NRZI mask); dm also has its polarity bit set (N15), so the pair is
; differential with no extra rows. Constants are raw line states:
;   J = dp 1, dm 1 (dm pin low)    K = dp 0, dm 0 (dm pin high)
;   SE0 = dp 0, dm 1 (both pins low)
; Packet: K (start), 3 bytes NRZI LSB first, SE0 SE0 J (end of packet).
; Party A = sender (host or device), B = receiver, MON = checker. The receiver
; re-centres on every edge (obs=track, N14), which NRZI data needs.
; Bit stuffing is not done yet (see STRATEGIES.md N16).
.lanes dp dm
.bitorder lsb
.period P0 100
.errvec init

init:  dp=1@A dm=1@A t=P0 ld.A ldc c1,3                     ; idle J (one bit at least), first byte
sop:   dp=0@A dm=0@A sync=dp:fall nowdt t=P0 obs=full       ; K: start of packet
nb:    ldc c0,8
bit:   dp=D@A dm=D@A shift t=P0 obs=track sync=dp:any jnz c0,bit
g:     st.A frame jnz c1,more
eop1:  dp=0@A dm=1@A t=P0 obs=full                          ; SE0
eop2:  dp=0@A dm=1@A t=P0 obs=full                          ; SE0
eopj:  dp=1@A dm=1@A t=P0 obs=full jmp init                 ; J
more:  ld.A jmp nb
