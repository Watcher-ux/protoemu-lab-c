; SPI mode 0 (CPOL=0, CPHA=0), MSB first, one byte per CS frame, full duplex.
; Party A = controller (owns CS, SCK, MOSI), party B = peripheral (owns MISO).
; Role A: controller. Role B: peripheral. Role MON: sniffs both directions.
; P0 = half SCK period - 1.
.lanes cs sck mosi miso
.bitorder msb
.period P0 9
.errvec idle

idle:  cs=1@A sck=0@A ld.A                    ; A: wait for a byte to send
       miso=- ld.B                            ; B: wait for its reply byte
       ldc c0,8
sel:   cs=0@A sck=0@A mosi=D@A miso=D@B sync=cs:fall t=P0 nowdt
rise:  cs=0@A sck=1@A mosi=D@A miso=D@B shift sync=sck:rise t=P0
fall:  cs=0@A sck=0@A mosi=D@A miso=D@B sync=sck:fall t=P0 jnz c0,rise
desel: cs=1@A sck=0@A sync=cs:rise t=P0 st.A
       st.B frame jmp idle
