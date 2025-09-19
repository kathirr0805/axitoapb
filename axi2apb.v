`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: Kathir
// 
// Create Date: 22.08.2023
// Design Name: AXI-to-APB Bridge
// Module Name: bridge
// Description: 
//   Simple AXI-to-APB bridge with burst handling.
//   Supports multiple slaves via PSEL1–PSEL4.
//   Uses FSM for transaction sequencing.
// 
// Note:
//   Logic is unchanged from original, only restructured and commented
//   for better readability and maintainability.
//
//////////////////////////////////////////////////////////////////////////////////

module bridge(
    input  wire        clk,
    input  wire        res_n,       // Active-low reset

    //=============================
    // AXI4-Lite READ ADDRESS CHANNEL
    //=============================
    input  wire        arvalid,     // Master -> Bridge: Read request valid
    input  wire [1:0]  arburst,     // Burst type (INCR/FIXED)
    input  wire [3:0]  arlen,       // Burst length
    input  wire [4:0]  araddr,      // Read address
    output wire        arready,     // Bridge -> Master: Ready to accept

    //=============================
    // AXI4-Lite READ DATA CHANNEL
    //=============================
    output reg  [15:0] rdata,       // Bridge -> Master: Read data
    output wire        rresp,       // Read response (OKAY only here)
    output wire        rlast,       // Last transfer in burst
    input  wire        rready,      // Master -> Bridge: Ready to accept
    output wire        rvalid,      // Bridge -> Master: Data valid

    //=============================
    // AXI4-Lite WRITE ADDRESS CHANNEL
    //=============================
    input  wire        awvalid,     // Master -> Bridge: Write address valid
    input  wire [4:0]  awaddr,      // Write address
    output wire        awready,     // Bridge -> Master: Ready to accept
    input  wire [3:0]  awlen,       // Burst length
    input  wire [1:0]  awburst,     // Burst type

    //=============================
    // AXI4-Lite WRITE DATA CHANNEL
    //=============================
    input  wire        wvalid,      // Master -> Bridge: Write data valid
    input  wire [15:0] wdata,       // Write data
    output wire        wready,      // Bridge -> Master: Ready to accept
    input  wire        wlast,       // Master -> Bridge: Last data beat

    //=============================
    // AXI4-Lite WRITE RESPONSE CHANNEL
    //=============================
    input  wire        bready,      // Master -> Bridge: Ready to accept response
    output wire        bvalid,      // Bridge -> Master: Response valid
    output wire        bresp,       // Write response (OKAY only here)

    //=============================
    // APB SLAVE INTERFACE
    //=============================
    output wire [2:0]  PADDR,       // APB Address
    output reg  [15:0] PWDATA,      // APB Write Data
    input  wire [15:0] PRDATA,      // APB Read Data
    output wire        PWRITE,      // APB Write Enable
    output wire        PENABLE,     // APB Enable
    output wire        PSEL1,       // APB Select Slave 1
    output wire        PSEL2,       // APB Select Slave 2
    output wire        PSEL3,       // APB Select Slave 3
    output wire        PSEL4,       // APB Select Slave 4
    input  wire        PREADY       // APB Ready
);

    //---------------------------------------
    // FSM States
    //---------------------------------------
    parameter IDLE        = 4'b0000,
              SETUP_M     = 4'b0001,
              SETUP_S     = 4'b0010,
              ACCESS_S    = 4'b0011,
              PREACCESS_M = 4'b0100,
              ACCESS_M    = 4'b0101,
              WSETUP_M    = 4'b0110,
              WPREACCESS_M= 4'b0111,
              WACCESS_M   = 4'b1000,
              WTERMINATE  = 4'b1001,
              WSETUP_S    = 4'b1010,
              WACCESS_S   = 4'b1011;

    reg [3:0] current_state, next_state = IDLE;

    //---------------------------------------
    // Internal Registers
    //---------------------------------------
    reg [1:0]  DWREQ = 0;           // Direction request: read/write
    reg [12:0] burst;               // Burst type (from AXI)
    reg [3:0]  lenS;                 // Slave-side transfer length
    reg [3:0]  lenM;                 // Master-side transfer length
    reg [4:0]  addr;                 // Current AXI address
    reg [15:0] DDATA [15:0];         // Data buffer for transfers
    reg [2:0]  DADDR = 0;            // APB word address
    integer i = 0;                   // Index counter
    reg last;                        // Last beat flag

    //---------------------------------------
    // Sequential: State Transition
    //---------------------------------------
    always @(posedge clk, negedge res_n) begin
        if (!res_n)
            current_state <= IDLE;
        else
            current_state <= next_state;
    end

    //---------------------------------------
    // Combinational: Next State Logic
    //---------------------------------------
    always @(*) begin
        // Default next state
        next_state = current_state;

        case (current_state)

            //---------------------------------
            // IDLE: wait for read or write request
            //---------------------------------
            IDLE: begin
                i      = 0;
                last   = 0;
                rdata  = 0;
                DWREQ  = 0;
                PWDATA = 0;

                if (arvalid) begin
                    next_state = SETUP_M;
                    DWREQ = 2'b01;  // read request
                end
                else if (awvalid) begin
                    next_state = WSETUP_M; // write request
                end
            end

            //---------------------------------
            // WRITE FSM
            //---------------------------------
            WSETUP_M: begin
                if (awvalid) begin
                    addr   = awaddr;
                    burst  = awburst;
                    lenS   = awlen + 1;
                    lenM   = awlen + 1;
                    DADDR  = addr % 8;
                    next_state = WPREACCESS_M;
                end else
                    next_state = IDLE;
            end

            WPREACCESS_M: begin
                if (wvalid)
                    next_state = WACCESS_M;
            end

            WACCESS_M: begin
                if (lenM != 0) begin
                    if (wlast)
                        next_state = WTERMINATE;
                    else
                        next_state = WPREACCESS_M;

                    DDATA[i] = wdata;

                    case (burst)
                        2'b00: i = i;
                        2'b01: i = i + 1;
                        default: i = i;
                    endcase

                    lenM = lenM - 1;
                end else
                    next_state = WTERMINATE;
            end

            WTERMINATE: begin
                if (bready) begin
                    next_state = WSETUP_S;
                    DWREQ = 2'b11; // write to slave
                end
            end

            WSETUP_S: begin
                next_state = WACCESS_S;
            end

            WACCESS_S: begin
                if (PREADY) begin
                    if (lenS != 0) begin
                        if (lenS == 1)
                            next_state = IDLE;
                        else
                            next_state = WSETUP_S;

                        i     = i - 1;
                        DADDR = DADDR + 1;
                        PWDATA= DDATA[i];
                        lenS  = lenS - 1;
                    end
                end else
                    next_state = IDLE;
            end

            //---------------------------------
            // READ FSM
            //---------------------------------
            SETUP_M: begin
                if (arvalid) begin
                    addr   = araddr;
                    burst  = arburst;
                    lenS   = arlen;
                    lenM   = arlen + 1;
                    DADDR  = addr % 8;
                    next_state = SETUP_S;
                end else
                    next_state = IDLE;
            end

            SETUP_S: begin
                if (PREADY) begin
                    DDATA[i] = PRDATA;
                    next_state = ACCESS_S;
                end
            end

            ACCESS_S: begin
                if (lenS != 0) begin
                    case (burst)
                        2'b00: DADDR = DADDR;
                        2'b01: DADDR = DADDR + 1;
                        default: DADDR = DADDR;
                    endcase
                    lenS = lenS - 1;
                    i    = i + 1;
                    next_state = SETUP_S;
                end else
                    next_state = PREACCESS_M;
            end

            PREACCESS_M: begin
                if (rready)
                    next_state = ACCESS_M;
            end

            ACCESS_M: begin
                if (lenM != 0) begin
                    if (lenM == 1) begin
                        last = 1;
                        next_state = IDLE;
                    end else
                        next_state = PREACCESS_M;

                    rdata = DDATA[i];
                    i     = i - 1;
                    lenM  = lenM - 1;
                end else
                    next_state = IDLE;
            end

            default: next_state = IDLE;

        endcase
    end

    //---------------------------------------
    // Output Assignments
    //---------------------------------------
    assign arready = (current_state == SETUP_M);
    assign PADDR   = DWREQ[0] ? DADDR : 3'd0;

    // APB Slave Selects based on AXI address range
    assign PSEL1 = ( (current_state==SETUP_M)||(current_state==SETUP_S)||(current_state==ACCESS_S)||
                     (current_state==WSETUP_S)||(current_state==WACCESS_S) ) ?
                     ((addr >= 5'b00000 && addr <= 5'b00111) ? 1 : 0) : 0;

    assign PSEL2 = ( (current_state==SETUP_M)||(current_state==SETUP_S)||(current_state==ACCESS_S)||
                     (current_state==WSETUP_S)||(current_state==WACCESS_S) ) ?
                     ((addr >= 5'b01000 && addr <= 5'b01111) ? 1 : 0) : 0;

    assign PSEL3 = ( (current_state==SETUP_M)||(current_state==SETUP_S)||(current_state==ACCESS_S)||
                     (current_state==WSETUP_S)||(current_state==WACCESS_S) ) ?
                     ((addr >= 5'b10000 && addr <= 5'b10111) ? 1 : 0) : 0;

    assign PSEL4 = ( (current_state==SETUP_M)||(current_state==SETUP_S)||(current_state==ACCESS_S)||
                     (current_state==WSETUP_S)||(current_state==WACCESS_S) ) ?
                     ((addr >= 5'b11000 && addr <= 5'b11111) ? 1 : 0) : 0;

    assign PWRITE  = (DWREQ[1] && (PSEL1 || PSEL2 || PSEL3 || PSEL4));
    assign PENABLE = (current_state == SETUP_S || current_state == ACCESS_S || current_state == WACCESS_S);

    // AXI responses
    assign rresp   = (current_state == ACCESS_M);
    assign rlast   = (rresp && last);
    assign rvalid  = (current_state == ACCESS_M);

    assign awready = (current_state == WSETUP_M);
    assign wready  = (current_state == WACCESS_M);
    assign bvalid  = (current_state == WTERMINATE);
    assign bresp   = (current_state == WTERMINATE);

endmodule
