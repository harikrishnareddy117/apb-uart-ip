# APB UART IP

APB-slave UART in SystemVerilog with configurable frame format, FIFOs, error flags and interrupt, verified with a self-checking testbench.

## Features
- APB slave interface (zero wait state) with `pslverr` on unmapped addresses
- 5 to 8 data bits, parity (none / even / odd), 1 or 2 stop bits
- 16-deep TX and RX FIFOs
- 16x oversampling receiver with start-bit validation
- Parity, framing and overrun error flags (write 1 to clear)
- Internal loopback mode
- Interrupt output: TX empty, RX FIFO threshold, error

## Register map
| Address | Name | Description |
|---|---|---|
| 0x00 | TXDATA | Write: push byte to TX FIFO |
| 0x04 | RXDATA | Read: pop byte from RX FIFO |
| 0x08 | STATUS | 0 tx_full, 1 tx_empty, 2 rx_full, 3 rx_empty, 4 parity_err, 5 frame_err, 6 overrun |
| 0x0C | BAUD | Divisor, baud = PCLK / (div x 16) |
| 0x10 | CTRL | 1:0 data bits (0 to 3 = 5 to 8), 2 parity_en, 3 parity_odd, 4 stop2, 5 loopback |
| 0x14 | INT_EN | 0 tx_empty, 1 rx threshold, 2 error |
| 0x18 | RX_THR | RX FIFO interrupt threshold |

## Architecture
APB slave and registers, TX FIFO, UART transmitter, UART receiver, RX FIFO and baud generator, all in `RTL/apb_uart.sv`.

## Verification
Directed self-checking testbench in `tb/tb_uart.sv`:
- 8N1, 7E1, 5O2, 8O1 loopback
- Parity error and framing error injection
- RX FIFO overrun
- RX threshold interrupt

## How to run
Run online in EDA Playground: YOUR-EDA-LINK

Or locally with Icarus Verilog:

https://edaplayground.com/x/rqu4


## Results
<img width="1849" height="648" alt="Waveform" src="https://github.com/user-attachments/assets/3ae04898-3605-4e94-9f20-92a73367f8aa" />
<img width="1789" height="751" alt="log" src="https://github.com/user-attachments/assets/8fed88ec-904b-4e4c-8316-66cfb0d6e7ff" />


## Future work
- UVM environment with APB and UART agents, scoreboard and register model
- Functional coverage and SystemVerilog assertions
