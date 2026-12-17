; Same as stream.pasm but with fixed-timing listener rows (no N14). Continuous NRZ stream (no start/stop per byte): one falling edge starts the
; frame, then bytes follow back to back, MSB first, with a 1-row gap between
; bytes. A listener has nothing to re-align on except the data edges, so this
; is where per-edge re-centring (obs=track, strategy N14) pays off.
; Party A = sender, B = receiver, MON = checker.
.lanes line
.bitorder msb
.period P0 520
.errvec init

init:  line=1@A ld.A ldc c0,8
sof:   line=0@A sync=line:fall nowdt t=P0 obs=full      ; frame start bit
bit:   line=D@A shift t=P0 obs=full jnz c0,bit
g1:    ld.A ldc c0,8                                     ; next byte
g2:    st.A frame jmp bit
