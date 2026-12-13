; I2C write transaction: START, N bytes from the controller each ACKed by the
; target, STOP. MSB first, open-drain SCL and SDA.
; Party A = controller (owns SCL and the data bits), party B = target (owns ACK).
; Role A: controller (TX FIFO holds address+W byte, then data bytes).
; Role B: target (RX FIFO gets every byte, drives ACK).
; Role MON: passive sniffer, checks START/STOP framing and that every ACK is low.
; P0 = half SCL period - 1. No clock stretching in v0.1.
; Byte count comes from c1 (here 2: address byte + one data byte).
.lanes scl sda
.opendrain scl sda
.bitorder msb
.period P0 9
.errvec resync          ; listeners: wait for a real STOP, then idle
.errvec.A abort         ; controller: generate a STOP, then idle

idle:  scl=1@A sda=1@A ld.A                       ; A: wait for the address byte
       ldc c1,2
start: scl=1@A sda=0@A sync=sda:fall t=P0 nowdt          ; listeners see SDA fall, check SCL high
       scl=0@A sync=scl:fall t=P0
byte:  ldc c0,8
bit0:  sda=D@A t=P0                                ; data changes while SCL low
       scl=1@A sda=D@A shift sync=scl:rise t=P0    ; listeners sample on SCL rise
       scl=0@A sync=scl:fall t=P0 jnz c0,bit0
ack0:  sda=0@B t=P0 soft st.A                      ; target pulls ACK, A lets go (soft: setup, not checked)
       scl=1@A sda=0@B sync=scl:rise t=P0          ; A and MON check ACK is low
       scl=0@A sync=scl:fall t=P0 jnz c1,more
stop:  sda=0@A t=P0
       scl=1@A sda=0@A sync=scl:rise t=P0
       sda=1@A scl=1@A sync=sda:rise t=P0 frame jmp idle
more:  ld.A jmp byte                               ; A: next byte

; error handling (the engine jumps here on any hard error)
abort: scl=0@A t=P0                                 ; controller: clean STOP
       sda=0@A t=P0
       scl=1@A t=P0
       sda=1@A t=P0 jmp idle
resync: scl=1@A sda=1@A sync=sda:rise nowdt soft jf resync  ; listeners: SDA rise with SCL high = STOP
       jmp idle
