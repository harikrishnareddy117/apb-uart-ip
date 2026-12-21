// ---------------- Synchronous FIFO (first-word-fall-through) ----------------
module sync_fifo #(
  parameter int WIDTH = 8,
  parameter int DEPTH = 16
)(
  input  logic             clk, rst_n,
  input  logic             wr_en,
  input  logic [WIDTH-1:0] wr_data,
  input  logic             rd_en,
  output logic [WIDTH-1:0] rd_data,
  output logic             full, empty,
  output logic [$clog2(DEPTH):0] count
);
  localparam int AW = $clog2(DEPTH);
  logic [WIDTH-1:0] mem [0:DEPTH-1];
  logic [AW-1:0]    wptr, rptr;

  wire do_wr = wr_en && !full;
  wire do_rd = rd_en && !empty;

  assign full    = (count == DEPTH);
  assign empty   = (count == 0);
  assign rd_data = mem[rptr];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wptr <= '0; rptr <= '0; count <= '0;
    end else begin
      if (do_wr) begin mem[wptr] <= wr_data; wptr <= wptr + 1'b1; end
      if (do_rd) rptr <= rptr + 1'b1;
      case ({do_wr, do_rd})
        2'b10:   count <= count + 1'b1;
        2'b01:   count <= count - 1'b1;
        default: count <= count;
      endcase
    end
  end
endmodule

// ---------------- Baud generator: tick16 = 16 x baud ----------------
module baud_gen (
  input  logic        clk, rst_n,
  input  logic [15:0] div,
  output logic        tick16
);
  logic [15:0] cnt;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n || div == 0) begin
      cnt <= '0; tick16 <= 1'b0;
    end else if (cnt >= div - 1'b1) begin
      cnt <= '0; tick16 <= 1'b1;
    end else begin
      cnt <= cnt + 1'b1; tick16 <= 1'b0;
    end
  end
endmodule

// ---------------- UART transmitter: 5-8 bits, parity, 1-2 stop ----------------
module uart_tx (
  input  logic       clk, rst_n, tick16,
  input  logic [3:0] nbits,              // 5..8
  input  logic       par_en, par_odd, stop2,
  input  logic [7:0] data,
  input  logic       data_valid,
  output logic       data_pop,
  output logic       tx
);
  typedef enum logic [2:0] {IDLE, START, DATA, PARITY, STOP} state_t;
  state_t     state;
  logic [3:0] tick_cnt, bit_idx, nbits_r;
  logic [7:0] shreg;
  logic       par_bit, par_en_r, stop2_r, stop_idx;

  wire [7:0] mask     = 8'hFF >> (4'd8 - nbits);
  wire       par_calc = ^(data & mask);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state <= IDLE; tx <= 1'b1; tick_cnt <= '0; bit_idx <= '0; nbits_r <= 4'd8;
      shreg <= '0; par_bit <= 1'b0; par_en_r <= 1'b0; stop2_r <= 1'b0;
      stop_idx <= 1'b0; data_pop <= 1'b0;
    end else begin
      data_pop <= 1'b0;
      case (state)
        IDLE: begin
          tx <= 1'b1; tick_cnt <= '0; bit_idx <= '0; stop_idx <= 1'b0;
          if (data_valid) begin
            shreg   <= data;
            nbits_r <= nbits; par_en_r <= par_en; stop2_r <= stop2;
            par_bit <= par_odd ? ~par_calc : par_calc;   // even: make total ones even
            data_pop <= 1'b1; state <= START;
          end
        end
        START: begin
          tx <= 1'b0;
          if (tick16) begin
            if (tick_cnt == 4'd15) begin tick_cnt <= '0; state <= DATA; end
            else tick_cnt <= tick_cnt + 1'b1;
          end
        end
        DATA: begin
          tx <= shreg[0];
          if (tick16) begin
            if (tick_cnt == 4'd15) begin
              tick_cnt <= '0;
              shreg    <= {1'b0, shreg[7:1]};
              if (bit_idx == nbits_r - 4'd1) state <= par_en_r ? PARITY : STOP;
              else bit_idx <= bit_idx + 1'b1;
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end
        PARITY: begin
          tx <= par_bit;
          if (tick16) begin
            if (tick_cnt == 4'd15) begin tick_cnt <= '0; state <= STOP; end
            else tick_cnt <= tick_cnt + 1'b1;
          end
        end
        STOP: begin
          tx <= 1'b1;
          if (tick16) begin
            if (tick_cnt == 4'd15) begin
              tick_cnt <= '0;
              if (stop2_r && !stop_idx) stop_idx <= 1'b1;
              else state <= IDLE;
            end else tick_cnt <= tick_cnt + 1'b1;
          end
        end
        default: state <= IDLE;
      endcase
    end
  end
endmodule

// ---------------- UART receiver: 16x oversampling + error flags ----------------
module uart_rx (
  input  logic       clk, rst_n, tick16,
  input  logic [3:0] nbits,
  input  logic       par_en, par_odd,
  input  logic       rx_in,
  output logic [7:0] data,
  output logic       data_valid,     // 1-clk pulse
  output logic       frame_err,      // 1-clk pulse, qualifies data_valid
  output logic       parity_err      // 1-clk pulse, qualifies data_valid
);
  typedef enum logic [2:0] {IDLE, START, DATA, PARITY, STOP} state_t;
  state_t     state;
  logic       rx_s1, rx_s2;
  logic [3:0] tick_cnt, bit_idx, nbits_r;
  logic [7:0] shreg;
  logic       par_en_r, par_odd_r, par_err_r;

  wire [7:0] aligned = shreg >> (4'd8 - nbits_r);          // LSB to bit 0
  wire       exp_par = par_odd_r ? ~(^aligned) : (^aligned);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_s1 <= 1'b1; rx_s2 <= 1'b1; state <= IDLE;
      tick_cnt <= '0; bit_idx <= '0; nbits_r <= 4'd8; shreg <= '0;
      par_en_r <= 1'b0; par_odd_r <= 1'b0; par_err_r <= 1'b0;
      data <= '0; data_valid <= 1'b0; frame_err <= 1'b0; parity_err <= 1'b0;
    end else begin
      rx_s1 <= rx_in; rx_s2 <= rx_s1;
      data_valid <= 1'b0; frame_err <= 1'b0; parity_err <= 1'b0;
      case (state)
        IDLE: if (!rx_s2) begin
          tick_cnt <= '0; nbits_r <= nbits; par_en_r <= par_en; par_odd_r <= par_odd;
          par_err_r <= 1'b0; state <= START;
        end
        START: if (tick16) begin
          if (tick_cnt == 4'd7) begin                       // middle of start bit
            if (!rx_s2) begin tick_cnt <= '0; bit_idx <= '0; state <= DATA; end
            else state <= IDLE;
          end else tick_cnt <= tick_cnt + 1'b1;
        end
        DATA: if (tick16) begin
          if (tick_cnt == 4'd15) begin
            tick_cnt <= '0;
            shreg    <= {rx_s2, shreg[7:1]};
            if (bit_idx == nbits_r - 4'd1) state <= par_en_r ? PARITY : STOP;
            else bit_idx <= bit_idx + 1'b1;
          end else tick_cnt <= tick_cnt + 1'b1;
        end
        PARITY: if (tick16) begin
          if (tick_cnt == 4'd15) begin
            par_err_r <= (rx_s2 != exp_par);
            tick_cnt <= '0; state <= STOP;
          end else tick_cnt <= tick_cnt + 1'b1;
        end
        STOP: if (tick16) begin
          if (tick_cnt == 4'd15) begin                      // middle of 1st stop bit
            data       <= aligned;
            data_valid <= 1'b1;
            frame_err  <= !rx_s2;
            parity_err <= par_en_r & par_err_r;
            tick_cnt <= '0; state <= IDLE;
          end else tick_cnt <= tick_cnt + 1'b1;
        end
        default: state <= IDLE;
      endcase
    end
  end
endmodule

// ---------------- APB slave UART top ----------------
// 0x00 TXDATA(W)  0x04 RXDATA(R)  0x08 STATUS(R, W1C bits 6:4)  0x0C BAUD
// 0x10 CTRL  [1:0] data bits-5  [2] parity_en  [3] parity_odd  [4] stop2  [5] loopback
// 0x14 INT_EN [0] tx_empty  [1] rx_count>=thr  [2] any error
// 0x18 RX_THR [4:0]
module uart_top (
  input  logic        pclk, presetn,
  input  logic        psel, penable, pwrite,
  input  logic [7:0]  paddr,
  input  logic [31:0] pwdata,
  output logic [31:0] prdata,
  output logic        pready, pslverr,
  output logic        irq,
  input  logic        rx,
  output logic        tx
);
  localparam logic [7:0] A_TX = 8'h00, A_RX = 8'h04, A_ST = 8'h08, A_BD = 8'h0C,
                         A_CT = 8'h10, A_IE = 8'h14, A_TH = 8'h18;

  logic [15:0] div_reg;
  logic [5:0]  ctrl;
  logic [2:0]  int_en;
  logic [4:0]  rx_thr;
  logic        perr_s, ferr_s, oerr_s, tick16;

  wire [3:0] nbits    = 4'd5 + {2'b00, ctrl[1:0]};
  wire       par_en   = ctrl[2];
  wire       par_odd  = ctrl[3];
  wire       stop2    = ctrl[4];
  wire       loopback = ctrl[5];

  wire apb_wr  = psel & penable &  pwrite;
  wire apb_rd  = psel & penable & ~pwrite;
  wire tx_push = apb_wr & (paddr == A_TX);
  wire rx_pop  = apb_rd & (paddr == A_RX);
  wire addr_ok = (paddr == A_TX) | (paddr == A_RX) | (paddr == A_ST) | (paddr == A_BD) |
                 (paddr == A_CT) | (paddr == A_IE) | (paddr == A_TH);
  assign pready  = 1'b1;
  assign pslverr = psel & penable & ~addr_ok;

  // TX path
  logic [7:0] txf_rd; logic txf_full, txf_empty, tx_pop, tx_line; logic [4:0] txf_cnt;
  sync_fifo #(.WIDTH(8), .DEPTH(16)) u_txf (
    .clk(pclk), .rst_n(presetn),
    .wr_en(tx_push), .wr_data(pwdata[7:0]),
    .rd_en(tx_pop),  .rd_data(txf_rd),
    .full(txf_full), .empty(txf_empty), .count(txf_cnt));

  baud_gen u_baud (.clk(pclk), .rst_n(presetn), .div(div_reg), .tick16(tick16));

  uart_tx u_tx (
    .clk(pclk), .rst_n(presetn), .tick16(tick16),
    .nbits(nbits), .par_en(par_en), .par_odd(par_odd), .stop2(stop2),
    .data(txf_rd), .data_valid(~txf_empty), .data_pop(tx_pop), .tx(tx_line));

  assign tx = loopback ? 1'b1 : tx_line;
  wire rx_line = loopback ? tx_line : rx;

  // RX path
  logic [7:0] rx_byte, rxf_rd;
  logic rx_valid, rx_ferr, rx_perr, rxf_full, rxf_empty;
  logic [4:0] rxf_cnt;
  uart_rx u_rx (
    .clk(pclk), .rst_n(presetn), .tick16(tick16),
    .nbits(nbits), .par_en(par_en), .par_odd(par_odd), .rx_in(rx_line),
    .data(rx_byte), .data_valid(rx_valid), .frame_err(rx_ferr), .parity_err(rx_perr));

  sync_fifo #(.WIDTH(8), .DEPTH(16)) u_rxf (
    .clk(pclk), .rst_n(presetn),
    .wr_en(rx_valid), .wr_data(rx_byte),
    .rd_en(rx_pop),   .rd_data(rxf_rd),
    .full(rxf_full), .empty(rxf_empty), .count(rxf_cnt));

  wire overrun_ev = rx_valid & rxf_full;                    // byte dropped
  wire st_wr      = apb_wr & (paddr == A_ST);

  // Registers
  always_ff @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      div_reg <= 16'd4; ctrl <= 6'b000011; int_en <= 3'b000; rx_thr <= 5'd1;
      perr_s <= 1'b0; ferr_s <= 1'b0; oerr_s <= 1'b0;
    end else begin
      if (apb_wr) begin
        case (paddr)
          A_BD:    div_reg <= pwdata[15:0];
          A_CT:    ctrl    <= pwdata[5:0];
          A_IE:    int_en  <= pwdata[2:0];
          A_TH:    rx_thr  <= pwdata[4:0];
          default: ;
        endcase
      end
      if (rx_valid && rx_perr)      perr_s <= 1'b1;
      else if (st_wr && pwdata[4])  perr_s <= 1'b0;
      if (rx_valid && rx_ferr)      ferr_s <= 1'b1;
      else if (st_wr && pwdata[5])  ferr_s <= 1'b0;
      if (overrun_ev)               oerr_s <= 1'b1;
      else if (st_wr && pwdata[6])  oerr_s <= 1'b0;
    end
  end

  always_comb begin
    case (paddr)
      A_RX:    prdata = {24'b0, rxf_rd};
      A_ST:    prdata = {25'b0, oerr_s, ferr_s, perr_s, rxf_empty, rxf_full, txf_empty, txf_full};
      A_BD:    prdata = {16'b0, div_reg};
      A_CT:    prdata = {26'b0, ctrl};
      A_IE:    prdata = {29'b0, int_en};
      A_TH:    prdata = {27'b0, rx_thr};
      default: prdata = 32'b0;
    endcase
  end

  // Interrupt
  wire any_err = perr_s | ferr_s | oerr_s;
  assign irq = (int_en[0] & txf_empty)
             | (int_en[1] & (rx_thr != 5'd0) & (rxf_cnt >= rx_thr))
             | (int_en[2] & any_err);
endmodule
