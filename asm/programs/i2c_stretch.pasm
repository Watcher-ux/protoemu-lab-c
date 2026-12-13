; I2C-style clock generation with clock stretching (lab-c readback demo).
; Party A = controller. It releases SCL, then reads it back: while a target
; holds SCL low the soft readback sets the flag and `jf` retries, so the high
; phase only starts once SCL is really high. Each completed clock is a frame.
.lanes scl sda
.opendrain scl sda
.period P0 8
.errvec lo

lo:   scl=0@A t=P0
hi:   scl=1@A t=P0 rb soft        ; released: did SCL really go high?
      jf hi                        ; no: a target is stretching, wait
      frame jmp lo
