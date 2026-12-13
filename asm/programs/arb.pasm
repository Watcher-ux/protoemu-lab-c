; Multi-controller arbitration on one open-drain line (lab-c readback demo).
; Two engines both run role A and send a byte at the same time, MSB first.
; Every bit reads back: an engine that releases the line (sends 1) but sees 0
; has lost, lets go at once and halts. The winner's byte arrives intact at a
; role-B listener, exactly as in I2C arbitration.
.lanes line
.opendrain line
.bitorder msb
.period P0 8
.errvec idle

idle: line=1@A ld.A ldc c0,8
bit:  line=D@A shift t=P0 obs=full rb soft
      jf lost
      jnz c0,bit
      st.A frame halt
lost: line=1@B by=B halt            ; owned by the other party: release it, no check
