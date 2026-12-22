// =======================================================================
// Energy-Efficient Distributed-Arithmetic (DA) FIR Filter with
// Activity-Driven Clock-Enable Gating
//
//   y[n] = h0*x[n] + h1*x[n-1] + ... + h7*x[n-7]
//
// - 8 taps, 16-bit signed input, 16-bit signed coefficients (Q1.14)
// - Multiplierless: two 4-input DA LUTs (taps 0-3, taps 4-7) + adder
// - Bit-serial, MSB-first: one bit-plane per clock, 16 clocks per output
// - Full-precision 32-bit output (exact y[n], in units of 2^-14);
//   truncate/round downstream if a narrower output is needed
// - Activity detector: |x[n] - x[n-1]| >= THRESHOLD -> compute this sample;
//   otherwise the DA engine stays idle (its registers' clock-enables are
//   low, so they hold their value and do not toggle) and filter_out holds.
// - GATING_ENABLE = 0 computes every sample (baseline for the
//   gating-ON vs gating-OFF power comparison).
//
// Timing: a new sample may be presented at most once every 17 clocks
// (1 load cycle + 16 bit cycles). output_valid pulses for one clock with
// filter_out already holding the new result.
// =======================================================================


// -----------------------------------------------------------------------
// activity_detector
// Compares each new valid sample with the previous one. compute_enable is
// a ONE-CYCLE start pulse issued on the clock after an "active" sample.
// -----------------------------------------------------------------------
module activity_detector #(
    parameter DATA_WIDTH    = 16,
    parameter THRESHOLD     = 16'd20,
    parameter GATING_ENABLE = 1
)(
    input                          clk,
    input                          rst,
    input                          sample_valid,
    input  signed [DATA_WIDTH-1:0] sample_in,
    output reg                     compute_enable
);

    reg  signed [DATA_WIDTH-1:0] prev_sample;
    wire signed [DATA_WIDTH:0]   diff;
    wire        [DATA_WIDTH:0]   abs_diff;

    assign diff     = sample_in - prev_sample;                    // 17-bit, no overflow
    assign abs_diff = diff[DATA_WIDTH] ? (~diff + 1'b1) : diff;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            prev_sample    <= {DATA_WIDTH{1'b0}};
            compute_enable <= 1'b0;
        end
        else if (sample_valid) begin
            prev_sample    <= sample_in;
            compute_enable <= (GATING_ENABLE == 0) ? 1'b1 : (abs_diff >= THRESHOLD);
        end
        else begin
            compute_enable <= 1'b0;     // pulse, not level
        end
    end

endmodule


// -----------------------------------------------------------------------
// sample_delay_line
// Holds the last 8 samples. Shifts on EVERY valid sample (never gated),
// so the window is always correct when computation resumes.
// -----------------------------------------------------------------------
module sample_delay_line #(
    parameter DATA_WIDTH = 16
)(
    input                          clk,
    input                          rst,
    input                          sample_valid,
    input  signed [DATA_WIDTH-1:0] sample_in,

    output signed [DATA_WIDTH-1:0] tap0,
    output signed [DATA_WIDTH-1:0] tap1,
    output signed [DATA_WIDTH-1:0] tap2,
    output signed [DATA_WIDTH-1:0] tap3,
    output signed [DATA_WIDTH-1:0] tap4,
    output signed [DATA_WIDTH-1:0] tap5,
    output signed [DATA_WIDTH-1:0] tap6,
    output signed [DATA_WIDTH-1:0] tap7
);

    reg signed [DATA_WIDTH-1:0] shift_reg [0:7];
    integer i;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            for (i = 0; i < 8; i = i + 1)
                shift_reg[i] <= {DATA_WIDTH{1'b0}};
        end
        else if (sample_valid) begin
            for (i = 7; i > 0; i = i - 1)
                shift_reg[i] <= shift_reg[i-1];
            shift_reg[0] <= sample_in;
        end
    end

    assign tap0 = shift_reg[0];
    assign tap1 = shift_reg[1];
    assign tap2 = shift_reg[2];
    assign tap3 = shift_reg[3];
    assign tap4 = shift_reg[4];
    assign tap5 = shift_reg[5];
    assign tap6 = shift_reg[6];
    assign tap7 = shift_reg[7];

endmodule


// -----------------------------------------------------------------------
// da_lut4
// 4-input DA lookup table: LUT[a] = sum_{i=0..3} a[i] * Hi.
// All 16 entries are elaboration-time constants (a ROM, no adders).
// Two instances (taps 0-3 and taps 4-7) replace one 2^8-entry LUT.
// -----------------------------------------------------------------------
module da_lut4 #(
    parameter LUT_WIDTH = 32,
    parameter signed [15:0] H0 = 16'sd0,
    parameter signed [15:0] H1 = 16'sd0,
    parameter signed [15:0] H2 = 16'sd0,
    parameter signed [15:0] H3 = 16'sd0
)(
    input      [3:0]                  address,
    output reg signed [LUT_WIDTH-1:0] lut_out
);

    always @(*) begin
        case (address)
            4'd0 : lut_out = 0;
            4'd1 : lut_out = H0;
            4'd2 : lut_out = H1;
            4'd3 : lut_out = H1 + H0;
            4'd4 : lut_out = H2;
            4'd5 : lut_out = H2 + H0;
            4'd6 : lut_out = H2 + H1;
            4'd7 : lut_out = H2 + H1 + H0;
            4'd8 : lut_out = H3;
            4'd9 : lut_out = H3 + H0;
            4'd10: lut_out = H3 + H1;
            4'd11: lut_out = H3 + H1 + H0;
            4'd12: lut_out = H3 + H2;
            4'd13: lut_out = H3 + H2 + H0;
            4'd14: lut_out = H3 + H2 + H1;
            4'd15: lut_out = H3 + H2 + H1 + H0;
            default: lut_out = 0;
        endcase
    end

endmodule


// -----------------------------------------------------------------------
// control_fsm
// On a compute_enable pulse, walks bit_index from BIT_WIDTH-1 (sign bit)
// down to 0, asserting bit_valid each cycle. is_first_bit marks the sign
// bit; done pulses for one cycle after the last (LSB) bit is accumulated.
// bit_valid doubles as the clock-enable of the DA engine registers.
// -----------------------------------------------------------------------
module control_fsm #(
    parameter BIT_WIDTH = 16
)(
    input             clk,
    input             rst,
    input             compute_enable,

    output reg [4:0]  bit_index,
    output reg        bit_valid,
    output reg        is_first_bit,   // current bit is the MSB (sign bit)
    output reg        is_last_bit,    // current bit is the LSB
    output reg        done,
    output            busy
);

    localparam IDLE    = 1'b0;
    localparam COMPUTE = 1'b1;

    reg state;
    assign busy = (state == COMPUTE);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state        <= IDLE;
            bit_index    <= 5'd0;
            bit_valid    <= 1'b0;
            is_first_bit <= 1'b0;
            is_last_bit  <= 1'b0;
            done         <= 1'b0;
        end
        else begin
            done <= 1'b0;

            case (state)
                IDLE: begin
                    if (compute_enable) begin
                        bit_index    <= BIT_WIDTH - 1;
                        bit_valid    <= 1'b1;
                        is_first_bit <= 1'b1;
                        is_last_bit  <= (BIT_WIDTH == 1);
                        state        <= COMPUTE;
                    end
                end

                COMPUTE: begin
                    is_first_bit <= 1'b0;
                    if (is_last_bit) begin
                        bit_valid   <= 1'b0;
                        is_last_bit <= 1'b0;
                        done        <= 1'b1;
                        state       <= IDLE;
                    end
                    else begin
                        bit_index   <= bit_index - 1'b1;
                        is_last_bit <= (bit_index == 5'd1);
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule


// -----------------------------------------------------------------------
// shift_accumulator
// MSB-first DA recurrence (exact, no bits are lost):
//     sign bit  : acc <= -LUT            (two's complement weight -2^(N-1))
//     other bits: acc <= (acc << 1) + LUT
// After N bits: acc = sum_i h_i * x_i exactly.
// Clock-enabled by bit_valid: holds (no toggling) while gated/idle.
// -----------------------------------------------------------------------
module shift_accumulator #(
    parameter ACC_WIDTH = 32
)(
    input                          clk,
    input                          rst,
    input                          bit_valid,
    input                          is_first_bit,
    input  signed [ACC_WIDTH-1:0]  lut_data,

    output reg signed [ACC_WIDTH-1:0] accumulator
);

    always @(posedge clk or posedge rst) begin
        if (rst)
            accumulator <= 0;
        else if (bit_valid) begin
            if (is_first_bit)
                accumulator <= -lut_data;
            else
                accumulator <= (accumulator <<< 1) + lut_data;
        end
    end

endmodule


// -----------------------------------------------------------------------
// output_register
// Captures the finished result and raises output_valid in the SAME cycle
// that filter_out shows the new value.
// -----------------------------------------------------------------------
module output_register #(
    parameter OUT_WIDTH = 32
)(
    input                            clk,
    input                            rst,
    input                            load,
    input  signed [OUT_WIDTH-1:0]    accumulator,

    output reg signed [OUT_WIDTH-1:0] filter_out,
    output reg                        output_valid
);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            filter_out   <= 0;
            output_valid <= 1'b0;
        end
        else begin
            output_valid <= load;
            if (load)
                filter_out <= accumulator;
        end
    end

endmodule


// -----------------------------------------------------------------------
// da_fir_top
// -----------------------------------------------------------------------
module da_fir_top #(
    parameter DATA_WIDTH    = 16,
    parameter ACC_WIDTH     = 32,
    parameter THRESHOLD     = 16'd20,
    parameter GATING_ENABLE = 1,
    // Q1.14 low-pass coefficients: scipy.signal.firwin(8, 0.25) * 2^14
    parameter signed [15:0] H0 = 16'sd58,
    parameter signed [15:0] H1 = 16'sd624,
    parameter signed [15:0] H2 = 16'sd2638,
    parameter signed [15:0] H3 = 16'sd4871,
    parameter signed [15:0] H4 = 16'sd4871,
    parameter signed [15:0] H5 = 16'sd2638,
    parameter signed [15:0] H6 = 16'sd624,
    parameter signed [15:0] H7 = 16'sd58
)(
    input                          clk,
    input                          rst,
    input                          sample_valid,   // pulse: sample_in is new this cycle
    input  signed [DATA_WIDTH-1:0] sample_in,

    output                         output_valid,   // pulse: filter_out holds the new result
    output signed [ACC_WIDTH-1:0]  filter_out,
    output                         busy            // DA engine computing (CE active)
);

    wire compute_enable;

    wire signed [DATA_WIDTH-1:0] tap0, tap1, tap2, tap3, tap4, tap5, tap6, tap7;

    wire [3:0]                  addr_lo, addr_hi;
    wire signed [ACC_WIDTH-1:0] lut_lo, lut_hi, lut_data;

    wire        bit_valid;
    wire        is_first_bit;
    wire        is_last_bit;
    wire        done;
    wire [4:0]  bit_index;

    wire signed [ACC_WIDTH-1:0] accumulator;

    // Activity detector (novelty)
    activity_detector #(
        .DATA_WIDTH(DATA_WIDTH),
        .THRESHOLD(THRESHOLD),
        .GATING_ENABLE(GATING_ENABLE)
    ) ACTIVITY (
        .clk(clk), .rst(rst),
        .sample_valid(sample_valid),
        .sample_in(sample_in),
        .compute_enable(compute_enable)
    );

    // Sample delay line (always captures every valid sample)
    sample_delay_line #(
        .DATA_WIDTH(DATA_WIDTH)
    ) DELAY (
        .clk(clk), .rst(rst),
        .sample_valid(sample_valid),
        .sample_in(sample_in),
        .tap0(tap0), .tap1(tap1), .tap2(tap2), .tap3(tap3),
        .tap4(tap4), .tap5(tap5), .tap6(tap6), .tap7(tap7)
    );

    // Current bit-plane, split into two 4-bit LUT addresses
    assign addr_lo = { tap3[bit_index], tap2[bit_index], tap1[bit_index], tap0[bit_index] };
    assign addr_hi = { tap7[bit_index], tap6[bit_index], tap5[bit_index], tap4[bit_index] };

    // DA LUTs: 2 x 4-input + adder
    da_lut4 #(.LUT_WIDTH(ACC_WIDTH), .H0(H0), .H1(H1), .H2(H2), .H3(H3))
        LUT_LO (.address(addr_lo), .lut_out(lut_lo));

    da_lut4 #(.LUT_WIDTH(ACC_WIDTH), .H0(H4), .H1(H5), .H2(H6), .H3(H7))
        LUT_HI (.address(addr_hi), .lut_out(lut_hi));

    assign lut_data = lut_lo + lut_hi;

    // Control FSM (obeys compute_enable)
    control_fsm #(
        .BIT_WIDTH(DATA_WIDTH)
    ) FSM (
        .clk(clk), .rst(rst),
        .compute_enable(compute_enable),
        .bit_index(bit_index),
        .bit_valid(bit_valid),
        .is_first_bit(is_first_bit),
        .is_last_bit(is_last_bit),
        .done(done),
        .busy(busy)
    );

    // Shift-accumulator (clock-enabled by bit_valid)
    shift_accumulator #(
        .ACC_WIDTH(ACC_WIDTH)
    ) ACC (
        .clk(clk), .rst(rst),
        .bit_valid(bit_valid),
        .is_first_bit(is_first_bit),
        .lut_data(lut_data),
        .accumulator(accumulator)
    );

    // Output register
    output_register #(
        .OUT_WIDTH(ACC_WIDTH)
    ) OUTREG (
        .clk(clk), .rst(rst),
        .load(done),
        .accumulator(accumulator),
        .filter_out(filter_out),
        .output_valid(output_valid)
    );

    // synthesis translate_off
    // A new sample during computation would change the taps mid-result.
    always @(posedge clk)
        if (!rst && sample_valid && busy && !is_last_bit)
            $display("[%0t] WARNING da_fir_top: sample_valid while DA engine busy (samples must be >= %0d clocks apart)",
                     $time, DATA_WIDTH + 1);
    // synthesis translate_on

endmodule
