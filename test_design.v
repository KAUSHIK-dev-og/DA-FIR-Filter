// -----------------------------------------------------------------------
// Self-checking testbench for da_fir_top (Verilog-2001: Questa/ModelSim,
// Icarus Verilog, EDA Playground).
//
// Two DUTs are driven with the same stimulus:
//   DUT_G : GATING_ENABLE = 1 -> output only for "active" samples
//   DUT_U : GATING_ENABLE = 0 -> output for every sample (baseline)
//
// Checks:
//   1. Directed: the original 28-sample stream against hard-coded
//      exact FIR results y[n] = sum h_i * x[n-i] (computed in Python).
//   2. Reference model: every output of both DUTs is compared against a
//      behavioural FIR + activity model kept inside this testbench.
//   3. No missing / extra output_valid pulses (output counts must match).
//   4. Phases: original stream, full-scale corner values, random
//      quiet/burst signal, and back-to-back samples at the minimum
//      17-clock spacing.
//
// Stimulus is driven and outputs are checked on the FALLING clock edge,
// so there are no testbench/DUT races on the rising edge.
// -----------------------------------------------------------------------
`timescale 1ns/1ps

module testbench;

    localparam DATA_WIDTH = 16;
    localparam ACC_WIDTH  = 32;
    localparam THRESHOLD  = 20;
    localparam N_SAMPLES  = 28;
    localparam N_DIRECTED = 5;
    localparam QDEPTH     = 1024;

    reg                          clk;
    reg                          rst;
    reg                          sample_valid;
    reg  signed [DATA_WIDTH-1:0] sample_in;

    wire                         out_valid_g, out_valid_u;
    wire signed [ACC_WIDTH-1:0]  filter_out_g, filter_out_u;
    wire                         busy_g, busy_u;

    // ---------------- DUTs ----------------
    da_fir_top #(.DATA_WIDTH(DATA_WIDTH), .ACC_WIDTH(ACC_WIDTH),
                 .THRESHOLD(THRESHOLD), .GATING_ENABLE(1)) DUT_G (
        .clk(clk), .rst(rst), .sample_valid(sample_valid), .sample_in(sample_in),
        .output_valid(out_valid_g), .filter_out(filter_out_g), .busy(busy_g));

    da_fir_top #(.DATA_WIDTH(DATA_WIDTH), .ACC_WIDTH(ACC_WIDTH),
                 .THRESHOLD(THRESHOLD), .GATING_ENABLE(0)) DUT_U (
        .clk(clk), .rst(rst), .sample_valid(sample_valid), .sample_in(sample_in),
        .output_valid(out_valid_u), .filter_out(filter_out_u), .busy(busy_u));

    initial clk = 0;
    always #5 clk = ~clk;

    // ---------------- reference model ----------------
    integer h [0:7];
    integer ref_taps [0:7];
    integer ref_prev;

    reg signed [ACC_WIDTH-1:0] q_g [0:QDEPTH-1];   // expected outputs, gated DUT
    reg signed [ACC_WIDTH-1:0] q_u [0:QDEPTH-1];   // expected outputs, ungated DUT
    integer wr_g, rd_g, wr_u, rd_u;

    integer errors, checks;
    integer k, diff_abs;
    reg signed [63:0] y;

    task model_push;
        input integer x;
        begin
            for (k = 7; k > 0; k = k - 1) ref_taps[k] = ref_taps[k-1];
            ref_taps[0] = x;
            y = 0;
            for (k = 0; k < 8; k = k + 1) y = y + h[k] * ref_taps[k];
            diff_abs = (x > ref_prev) ? (x - ref_prev) : (ref_prev - x);
            ref_prev = x;
            q_u[wr_u] = y; wr_u = wr_u + 1;
            if (diff_abs >= THRESHOLD) begin
                q_g[wr_g] = y; wr_g = wr_g + 1;
            end
        end
    endtask

    // Send one sample; 'spacing' = clocks between consecutive samples.
    task send_sample;
        input integer x;
        input integer spacing;
        begin
            @(negedge clk);
            sample_in    = x;
            sample_valid = 1'b1;
            model_push(x);
            @(negedge clk);
            sample_valid = 1'b0;
            repeat (spacing - 2) @(negedge clk);
        end
    endtask

    // ---------------- checkers (falling edge) ----------------
    reg signed [ACC_WIDTH-1:0] directed_exp [0:N_DIRECTED-1];

    always @(negedge clk) begin
        if (!rst && out_valid_g) begin
            checks = checks + 1;
            if (rd_g >= wr_g) begin
                $display("[FAIL] gated   : unexpected output_valid, filter_out=%0d", filter_out_g);
                errors = errors + 1;
            end else begin
                if (filter_out_g !== q_g[rd_g]) begin
                    $display("[FAIL] gated   #%0d: filter_out=%0d expected=%0d", rd_g, filter_out_g, q_g[rd_g]);
                    errors = errors + 1;
                end
                // directed (hard-coded, independent of the TB model)
                if (rd_g < N_DIRECTED) begin
                    checks = checks + 1;
                    if (filter_out_g === directed_exp[rd_g])
                        $display("[PASS] directed #%0d: filter_out=%0d", rd_g, filter_out_g);
                    else begin
                        $display("[FAIL] directed #%0d: filter_out=%0d expected=%0d", rd_g, filter_out_g, directed_exp[rd_g]);
                        errors = errors + 1;
                    end
                end
                rd_g = rd_g + 1;
            end
        end

        if (!rst && out_valid_u) begin
            checks = checks + 1;
            if (rd_u >= wr_u) begin
                $display("[FAIL] ungated : unexpected output_valid, filter_out=%0d", filter_out_u);
                errors = errors + 1;
            end else begin
                if (filter_out_u !== q_u[rd_u]) begin
                    $display("[FAIL] ungated #%0d: filter_out=%0d expected=%0d", rd_u, filter_out_u, q_u[rd_u]);
                    errors = errors + 1;
                end
                rd_u = rd_u + 1;
            end
        end
    end

    // ---------------- stimulus ----------------
    reg signed [DATA_WIDTH-1:0] samples [0:N_SAMPLES-1];
    integer i, seed, val, phase_start_g;

    task phase_report;
        input [8*24-1:0] name;
        begin
            repeat (25) @(negedge clk);   // drain
            $display("[INFO] phase %0s done: gated outputs so far=%0d, ungated=%0d, errors=%0d",
                     name, rd_g, rd_u, errors);
        end
    endtask

    initial begin
        h[0]=58; h[1]=624; h[2]=2638; h[3]=4871; h[4]=4871; h[5]=2638; h[6]=624; h[7]=58;
        for (k = 0; k < 8; k = k + 1) ref_taps[k] = 0;
        ref_prev = 0;
        wr_g = 0; rd_g = 0; wr_u = 0; rd_u = 0;
        errors = 0; checks = 0;
        seed = 12345;

        samples[0]=0;    samples[1]=3;    samples[2]=4;    samples[3]=0;
        samples[4]=-5;   samples[5]=-5;   samples[6]=-4;   samples[7]=2;
        samples[8]=1;    samples[9]=4;    samples[10]=-3;  samples[11]=-1;
        samples[12]=500; samples[13]=2000;samples[14]=6000;samples[15]=8000;
        samples[16]=8000;samples[17]=8000;samples[18]=8000;samples[19]=8000;
        samples[20]=0;   samples[21]=-3;  samples[22]=-1;  samples[23]=5;
        samples[24]=-3;  samples[25]=-1;  samples[26]=2;   samples[27]=2;

        // exact y[n] = sum h_i * x[n-i] for the 5 active samples (12,13,14,15,20)
        directed_exp[0] = 47307;
        directed_exp[1] = 433887;
        directed_exp[2] = 2906808;
        directed_exp[3] = 11909269;
        directed_exp[4] = 128996000;

        rst = 1; sample_valid = 0; sample_in = 0;
        repeat (3) @(negedge clk);
        rst = 0;

        // Phase 1: original directed stream, 20-clock spacing
        for (i = 0; i < N_SAMPLES; i = i + 1)
            send_sample(samples[i], 20);
        phase_report("1-directed");

        // Phase 2: full-scale corners (sign-bit handling, max |diff|)
        send_sample( 32767, 20); send_sample(-32768, 20); send_sample( 32767, 20);
        send_sample(-32768, 20); send_sample(-32768, 20); send_sample(-32768, 20);
        send_sample(-32768, 20); send_sample(-32768, 20); send_sample(-32768, 20);
        send_sample(-32768, 20); send_sample( 32767, 20); send_sample( 32767, 20);
        send_sample( 32767, 20); send_sample( 32767, 20); send_sample( 32767, 20);
        send_sample( 32767, 20); send_sample( 32767, 20); send_sample(-1, 20);
        send_sample(-20, 20);    send_sample(-1, 20);     send_sample(18, 20);
        phase_report("2-corners");

        // Phase 3: random quiet noise (+-8) with occasional large bursts
        for (i = 0; i < 300; i = i + 1) begin
            if ((i % 50) >= 35)
                val = $random(seed) % 32768;          // burst
            else
                val = $random(seed) % 9;              // quiet: -8..8
            send_sample(val, 20);
        end
        phase_report("3-random");

        // Phase 4: back-to-back at minimum spacing (17 clocks)
        for (i = 0; i < 60; i = i + 1)
            send_sample($random(seed) % 32768, 17);
        phase_report("4-min-spacing");

        // ---------------- summary ----------------
        if (rd_g != wr_g) begin
            $display("[FAIL] gated DUT: %0d outputs expected, %0d received", wr_g, rd_g);
            errors = errors + 1;
        end
        if (rd_u != wr_u) begin
            $display("[FAIL] ungated DUT: %0d outputs expected, %0d received", wr_u, rd_u);
            errors = errors + 1;
        end

        $display("\n[INFO] samples sent=%0d, gated outputs=%0d (%0d%% of samples computed), ungated outputs=%0d",
                 wr_u, rd_g, (100 * rd_g) / wr_u, rd_u);
        if (errors == 0)
            $display("=== ALL %0d CHECKS PASSED ===", checks);
        else
            $display("=== %0d CHECK(S) FAILED (of %0d) ===", errors, checks);
        $finish;
    end

    initial begin
        $dumpfile("waveform.vcd");
        $dumpvars(0, testbench);
    end

endmodule
