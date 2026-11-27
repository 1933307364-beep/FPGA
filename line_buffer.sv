`timescale  1ns/1ps
// One-line delay RAM.  The normal case uses a LINE-entry circular buffer and
// produces one delayed sample after the buffer has first filled.  LINE=1 is a
// legal boundary case: $clog2(1) is zero, which cannot be used as a packed
// address width, so the address is forced to one bit and both addresses stay
// at zero.  These guards change only parameter-boundary elaboration/behavior;
// they do not add a clock to the normal LINE>1 path.
module  line_buffer#(
    parameter       LINE            =           3840    ,
    parameter       DATA_WIDTH      =           12      ,
    parameter       RAM_STYLE       =           "block" //distributed or block
)(
    input                           clkin       ,
    input                           rst_n       ,
    input                           wr_en       ,
    input       [DATA_WIDTH-1:0]    din         ,
    output  reg [DATA_WIDTH-1:0]    dout

);

// $clog2(1)==0 would create an illegal [ -1:0 ] address declaration.
localparam          addr_width   =   (LINE <= 1) ? 1 : $clog2(LINE);
wire                            rd_en;
(*ram_style = RAM_STYLE*) reg     [DATA_WIDTH-1:0]        data_mem    [0:LINE-1];
reg     [addr_width-1:0]        wr_addr , rd_addr;
reg                             first_full;

initial     begin
    for(int i = 0 ; i <= LINE-1 ; i++)begin
            data_mem[i]     =   {DATA_WIDTH{1'b0}};
    end
end

always @ (posedge clkin)begin
    if(rst_n == 1'b0)begin
        wr_addr     <=      {addr_width{1'b0}};
    end else if(LINE <= 1)begin
        // For a one-entry RAM the sole location is always selected.
        wr_addr     <=      {addr_width{1'b0}};
    end else if(wr_en & wr_addr == LINE-1)begin
        wr_addr     <=      {addr_width{1'b0}};
    end else if(wr_en)begin
        wr_addr     <=      wr_addr + 1'd1;
    end
end

always @ (posedge clkin)begin
    if(rst_n == 1'b0)begin
        first_full  <=      1'b0;
    end else if((LINE <= 1) && wr_en)begin
        // The first write fills a one-entry buffer; the following write can
        // then read the previous sample through the usual rd_en path.
        first_full  <=      1'b1;
    end else if(wr_en & wr_addr == LINE-2)begin
        first_full  <=      1'b1;
    end
end

always @ (posedge clkin)begin
    if(rst_n == 1'b0)begin
        rd_addr     <=      {addr_width{1'b0}};
    end else if(LINE <= 1)begin
        // Keep the read pointer at the only valid RAM address.
        rd_addr     <=      {addr_width{1'b0}};
    end else if(rd_en & rd_addr == LINE-1)begin
        rd_addr     <=      {addr_width{1'b0}};
    end else if(rd_en)begin
        rd_addr     <=      rd_addr + 1'd1;
    end
end

always @ (posedge clkin)begin
    if(wr_en)begin
        data_mem[wr_addr]   <=  din;
    end
end

always @ (posedge clkin)begin
    if(rst_n == 1'b0)begin
        dout        <=      {DATA_WIDTH{1'b0}};
    end else if(rd_en)begin
        dout        <=      data_mem[rd_addr];
    end
end

assign  rd_en   =   first_full & wr_en;

endmodule
