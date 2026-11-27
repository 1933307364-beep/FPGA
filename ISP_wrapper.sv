`timescale 1ns/1ps
module ISP_wrapper #(
    parameter H_TOTAL   = 12'd1280  ,
    parameter V_TOTAL   = 12'd960   ,
    parameter PWTH      = 10        ,
    parameter AE_MAX    = 12'd960   ,
    parameter BRT_THL   = 8'd6
)(
    input                   clk                 ,
    input                   rst_n               ,

    input       [7:0]       brt_tagt            ,
    output      [7:0]       comp_hcg            ,
    output      [7:0]       comp_mcg            ,
    output                  cfg_update_en       ,
    output      [11:0]      ae_value            ,
    output      [11:0]      lcg_value           ,
    output      [11:0]      hcg_value           ,
    output                  LCG_EN              ,

    input       [7:0]       Sat_LEVEL           ,
    input       [7:0]       Aec_LEVEL           ,
    input                   vs_in               ,
    input                   de_in               ,
    input       [PWTH-1:0]  data_in             ,
    output                  vs_out              ,
    output                  de_out              ,
    output      [7:0]       data_out            ,
    output      [11:0]      osd_top             ,
    output      [11:0]      osd_left            ,
    output      [11:0]      osd_high            ,
    output      [11:0]      osd_width
);

wire    [PWTH-1:0]          dpc_data;
wire                        dpc_de;
wire                        dpc_vs;

defect_pixel_corr#(
    .H_TOTAL (H_TOTAL       ),
    .V_TOTAL (V_TOTAL       ),
    .PWTH    (PWTH          )
)defect_pixel_corr_inst(
    .clkin      (clk            ),
    .rst_n      (rst_n          ),
    .de_in      (de_in          ),
    .vs_in      (vs_in          ),
    .din        (data_in        ),
    .dout       (dpc_data       ),
    .de_out     (dpc_de         ),
    .vs_out     (dpc_vs         )
);

wire    [7:0]       aec_data;

assign      aec_data    =   dpc_data[9:2];//dpc_data[9] ? 8'd255 : dpc_data[8:1];//

wire    [7:0]       cur_brt_out;
wire    [9:0]       cg_index;

AEC_AGC_HLS1301 #(
    .H_TOTAL     (H_TOTAL   ),               // 水平总像素
    .V_TOTAL     (V_TOTAL   ),               // 垂直总行数
    .PWTH_AE     (12        ),                 // AE 曝光值位宽
    .PWTH_AG     (12        ),                 // AG 增益值位宽
    .AE_MAX      (AE_MAX    ),               // LCG 曝光上限
    .BRI_THL     (15         ),                 // 亮度变化死区阈值
    .VS_POLAR    (1'b0      )                   // VSYNC 有效极性: 0=低有效, 1=高有效
)AEC_AGC_L1301_LCG(
    .clkin          (clk                    ),          // 系统时钟
    .rst_n          (rst_n                  ),          // 异步复位 (低有效)
    .de_in          (dpc_de                 ),          // 数据有效
    .vs_in          (dpc_vs                 ),          // 场同步
    .din            (aec_data               ),            // 像素灰度输入
    .coe_image      (Aec_LEVEL              ),      // 裁剪系数 (0~100)
    .brt_tagt       (8'd47                     ),       // 亮度目标值
    .cur_brt_out    (cur_brt_out            ),    // 当前帧亮度 (均值)
    .up_cfg_en      (cfg_update_en          ),      // 配置更新使能
    .ae_value       (ae_value               ),       // AE 曝光值 (LCG)
    .mcg_value      (lcg_value              ),      // MCG 增益值
    .hcg_value      (hcg_value              ),      // HCG 增益值
    .comp_mcg       (comp_mcg               ),
    .osd_top        (osd_top                ),
    .osd_left       (osd_left               ),
    .osd_high       (osd_high               ),
    .osd_width      (osd_width              ),
    .comp_hcg       (comp_hcg               ),
    .cg_index       (cg_index               ),
    .LCG_EN         (LCG_EN                 )// 当前 CG 模式
);

wire        [9:0]           dhd_data;
wire                        dhd_de;
wire                        dhd_vs;

del_high_det#(
    .PWTH       (10     ),
    .K_WIDTH    (10     ),
    .H_TOTAL    (H_TOTAL),
    .V_TOTAL    (V_TOTAL),
    .COE        (9      ),
    .BRI_THL    (450    )
)del_high_det_inst(
    .clkin  (clk            ),
    .rst_n  (rst_n          ),
    .K_in   (10'd800        ),//1.4 COE为9时为717
    .de_in  (dpc_de         ),
    .vs_in  (dpc_vs         ),
    .din    (dpc_data       ),
    .dout   (dhd_data       ),
    .de_out (dhd_de         ),
    .vs_out (dhd_vs         )
);

wire           [PWTH-1:0]      median_data;
wire                           median_de;
wire                           median_vs;

switch_median_filter#(
    .H_TOTAL     (H_TOTAL ),
    .V_TOTAL     (V_TOTAL ),
    .PWTH        (PWTH    ),
    .WIN_SIZE    (3       ),
    .VS_POLAR    (0       )
)switch_median_filter(
    .clkin       (clk           ),
    .rst_n       (rst_n         ),
    .Threshold   (10'd32        ),
    .de_in       (dhd_de        ),
    .vs_in       (dhd_vs        ),
    .din         (dhd_data      ),
    .de_out      (median_de     ),
    .vs_out      (median_vs     ),
    .dout        (median_data   )
);

reg             vs_r;

reg     [9:0]   gif_coef;
reg             gif_en;

always @(posedge clk)begin
    vs_r        <=      median_vs;

    if(~vs_r & median_vs & ((comp_hcg != 8'd0) | (comp_mcg != 8'd0)))begin
        gif_en      <=      1'b1;
    end else if(~vs_r & median_vs)begin
        gif_en      <=      1'b0;
    end

    if(~vs_r & median_vs)begin
        gif_coef        <=          (cg_index+1'd1)*2'd3;
    end
end

wire    [9:0]   guided_data;
wire            guided_de;
wire            guided_vs;

guided_filter_win_param#(
    .DATA_WIDTH  (PWTH      ),       // 数据位宽 (>= 8且<= 20)
    .EPS_WIDTH   (PWTH      ),       // Eps  位宽
    .KWIN        (3         ),       // 窗口尺寸 (奇数 >= 3, 如 3→3×3, 5→5×5)
    .PREC_EXTRA  (3         ),       // 均值量化额外精度位 (越大精度越高)
    .H_TOTAL     (H_TOTAL   ),
    .V_TOTAL     (V_TOTAL   )
)guided_filter_win_param(
    .clkin   (clk           ),
    .rst_n   (rst_n         ),
    .de_in   (median_de     ),
    .vs_in   (median_vs     ),
    .enable  (gif_en        ),
    .Eps     (gif_coef      ),
    .din     (median_data   ),
    .tin     (median_data   ),
    .de_out  (guided_de     ),
    .vs_out  (guided_vs     ),
    .dout    (guided_data   )
);

wire                cont_de;
wire                cont_vs;
wire     [9:0]      cont_data;

contrast_filter#(
    .H_TOTAL   (H_TOTAL   ),
    .V_TOTAL   (V_TOTAL   ),
    .PWTH      (PWTH      ),
    .A_WIDTH   (2         ),
    .COE       (1         ),
    .USE_TYPE  (1         )   //1时为USM锐化，效果好，0时为拉普拉斯锐化
)contrast_filter_inst(
    .clkin      (clk            ),
    .rst_n      (rst_n          ),
    .vs_in      (guided_vs      ),
    .de_in      (guided_de      ),
    .A_in       (2'd2           ),
    .din        (guided_data    ),
    .vs_out     (cont_vs        ),
    .de_out     (cont_de        ),
    .dout       (cont_data      )
);


// The configured gain is 1144/1024; eleven bits cover 0..2047 without truncation.
localparam  CONTRAST_GAIN_WIDTH = 11;
reg     [CONTRAST_GAIN_WIDTH-1:0] Gain_Y;

always @(posedge clk)begin
    Gain_Y          <=      11'd1144;
end

wire    [9:0]           sat_data;
wire                    sat_de;
wire                    sat_vs;

contrast_adjust#(
    .COE    (10     ),
    .PWTH   (10     ),
    .GAIN_WIDTH (CONTRAST_GAIN_WIDTH)
)contrast_adjust(
    .clkin  (clk            ),
    .rst_n  (rst_n          ),
    .de_in  (cont_de        ),
    .hs_in  (),
    .vs_in  (cont_vs        ),
    .din    (cont_data      ),
    .Gain_Y (Gain_Y         ),
    .de_out (sat_de         ),
    .hs_out (),
    .vs_out (sat_vs         ),
    .dout   (sat_data       )
);

wire           [PWTH-1:0]          tmo_data;
wire                               tmo_de;
wire                               tmo_vs;

TMO#(
    .PWTH        (10        )
)TMO_inst(
    .clkin       (clk        ),
    .din         (sat_data   ),
    .de_in       (sat_de     ),
    .vs_in       (sat_vs     ),
    .de_out      (tmo_de     ),
    .vs_out      (tmo_vs     ),
    .dout        (tmo_data   )
);


assign      data_out=   tmo_data[9:2];
assign      de_out  =   tmo_de;
assign      vs_out  =   tmo_vs;


endmodule
