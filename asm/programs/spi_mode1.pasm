; SPI mode 1 (CPOL=0, CPHA=1), MSB first, one byte per CS frame, full duplex.
; Data changes on the leading (rising) SCK edge and is sampled on the trailing one.
; Party A = controller (owns CS, SCK, MOSI), party B = peripheral (owns MISO).
; Modes 2 and 3 need no program of their own (strategy N15): load spi_mode0 or
; this program and set the SCK lane's polarity bit (its pin-map register, bit 7), so CPOL
; is a pin property and each engine's 32-row memory needs one program per phase.
; P0 = half SCK period - 1.
.lanes cs sck mosi miso
.bitorder msb
.period P0 9
.errvec idle

idle:  cs=1@A sck=0@A ld.A                    ; A: wait for a byte to send
       miso=- ld.B                            ; B: wait for its reply byte
       ldc c0,8
sel:   cs=0@A sck=0@A sync=cs:fall t=P0 nowdt
lead:  cs=0@A sck=1@A mosi=D@A miso=D@B sync=sck:rise t=P0
trail: cs=0@A sck=0@A mosi=D@A miso=D@B shift sync=sck:fall t=P0 jnz c0,lead
desel: cs=1@A sck=0@A sync=cs:rise t=P0 st.A
       st.B frame jmp idle
