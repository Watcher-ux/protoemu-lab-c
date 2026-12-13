; UART 8N1, LSB first. Party A = transmitter, party B = receiver.
; Role A: transmits bytes from the TX FIFO.
; Role B: receives into the RX FIFO, checks start and stop bits.
; Role MON: same as B but never drives anything (passive checker).
; P0 = cycles per bit - 1 (one fetch cycle is added per row).
; 115200 baud at 60 MHz: 60e6/115200 = 520.8 -> P0 = 520.
.lanes line
.bitorder lsb
.period P0 520
.errvec idle

idle:  line=1@A ld.A ldc c0,8                 ; A: idle high, wait for a byte
start: line=0@A sync=line:fall nowdt t=P0 obs=full  ; B/MON re-centre on the start edge
bit:   line=D@A shift t=P0 obs=full jnz c0,bit
stop:  line=1@A t=P0 obs=half st.A frame jmp idle  ; listeners end mid-stop
