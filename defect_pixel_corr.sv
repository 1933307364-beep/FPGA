// Abstract     : 采用中值梯度滤波法进行dpc
// 算法过程：
//  ______ ______ ______
// |      |      |      |
// |  P1  |  P2  |  P3  |
// |______|______|______|
// |      |      |      |
// |  P4  |  Pc  |  P5  |
// |______|______|______|
// |      |      |      |
// |  P6  |  P7  |  P8  |
// |______|______|______|
//
// 1、计算四个方向的梯度：
//    水平：
//         Dh1 = |P1 + P3 - 2*P2|
//         Dh2 = |P4 + P5 - 2*Pc|
//         Dh3 = |P6 + P8 - 2*P7|
//    垂直：
//         Dv1 = |P1 + P6 - 2*P4|
//         Dv2 = |P2 + P7 - 2*Pc|
//         Dv3 = |P3 + P8 - 2*P5|
//    45°：
//         D45_1 = 2*|P4 - P2|
//         D45_2 = |P3 + P6 - 2*Pc|
//         D45_3 = 2*|P7 - P5|
//    135°：
//         D135_1 = 2*|P2 - P5|
//         D135_2 = |P1 + P8 - 2*Pc|
//         D135_3 = 2*|P7 - P4|
//
// 2、取出各个方向梯度绝对值的中值，并求出4个中值的最小值作为边缘方向：
//    min_grad = min(median_Dh, median_Dv, median_D45, median_D135);
// 
// 3、如果最小梯度方向为水平或者竖直，若过Pc的那个梯度的绝对值 > 同方向的另外两个梯度绝对值的和
//    的4倍，则Pc为坏点；
//
// 4、如果是45°方向，则计算135°三个梯度绝对值的两两之差的绝对值的和
//    D135_sum = |D135_1 - D135_2| + |D135_1 - D135_3| + |D135_2 - D135_3|
//    如果D135_sum < 100，若此时
//    D45_2 > 3*(D45_1 + D45_3) 且 D135_2 > 3*(D135_1 + D135_3)，则Pc为坏点；
//    如果D135_sum ≥ 100，则若
//    D45_2 > 3*(D45_1 + D45_3)，Pc就为坏点；
//
// 5、135°方向和45°相反的方向计算和判断即可；
//
// 6、为减少漏判，当Pc小于15且周围点都大于Pc 40以上（即差值超过40），则Pc为坏点；如果Pc大于230，
//    且周围的点都小于Pc 30以下（即差值超过30），则Pc为坏点；
//
// 7、边缘为水平方向，且判断为坏点，如果|P4 - Pc| < |Pc - P5|，则Pc更靠近P4，则校正后的Pc为：
//    output = P4 + (P2 + P7 - P1 - P6)/2；否则
//    output = P5 + (P2 + P7 - P3 - P8)/2；
//
// 8、边缘为竖直方向，且判断为坏点，如果|P2 - Pc| < |Pc - P7|，则Pc更靠近P2，则校正后的Pc为：
//    output = P2 + (P4 + P5 - P1 - P3)/2；否则
//    output = P7 + (p4 + P5 - P6 - P8)/2；
//
// 9、边缘为45°方向，且判断为坏点，如果|P3 - Pc| < |Pc - P6|，则Pc更靠近P3，则校正后的Pc为：
//    output = P3 + (P4 + P7 - P2 - P5)/2；否则
//    output = P6 + (P2 + P5 - P4 - P7)/2；
//
// 10、边缘为135°方向，且判断为坏点，如果|P1 - Pc| < |Pc - P8|，则Pc更靠近P1，校正后的Pc为：
//    output = P1 + (P5 + P7 - P2 - P4)/2；否则
//    output = P8 + (P2 + P4 - P5 - P7)/2；
//
// 11、如果是6中描述的坏点情况，则Pc的校正值取外围8个点的中值（这里取均值）。
//-------------------------------------------------------------------------------------------------
`timescale  1ns/1ps
module  defect_pixel_corr#(
    parameter       H_TOTAL = 1920  ,
    parameter       V_TOTAL = 1080  ,
    parameter       PWTH    = 12
)(
    input                               clkin       ,
    input                               rst_n       ,
    input                               de_in       ,
    input                               vs_in       ,
    input           [PWTH-1:0]          din         ,
    
    output  reg     [PWTH-1:0]          dout        ,
    output  reg                         de_out      ,
    output  reg                         vs_out
);

wire    [PWTH-1:0]      win_data    [0:2][0:2];
reg     [PWTH-1:0]      win_data_r1 [0:2][0:2];
reg     [PWTH-1:0]      win_data_r2 [0:2][0:2];
wire                    win_de;
wire                    win_vs;

Set_padding#(
    .WIDTH       	    (PWTH       ),//低延时模式下latency 2+PAD_COL/2*clkin
    .COL         	    (H_TOTAL    ),
    .ROW         	    (V_TOTAL    ),    
    .PAD_ROW     	    (3          ),
    .PAD_COL     	    (3		    ),
    .External_sync 	    ("off"      ),   //off时外同步关闭，低延时模式关闭时自己产生数据时序；要求在取窗口完成前，下帧数据不可以输入。
                                                        //on时外同步，延时相对于de_ext latency为2+PAD_COL/2*clk打开，低延时模式时使用外部时序in。外同步下，de_ext在出现PAD_ROW/2个de_in之前必须为低，之后与de_in完全一致或者de_ext必须在出现PAD_ROW/2个de_in之前为低，在下一帧开始前与de_in不能同时拉高
    .Low_Latency_Mode   ("off"	    )//on or off,低延时模式打开时会丢图像底部PAD_ROW/2行数据，且顶部PAD_ROW/2行数据异常，关闭时会带来更大的延时，建议在过DDR前使用
)Set_padding_inst(
    .clkin      (clkin              ),
    .rst_n      (rst_n              ),
    .de_in      (de_in              ),
    .de_ext	    (),
    .vs_ext	    (),
    .vs_in      (vs_in              ),
    .din        (din                ),
    .dout       (win_data           ),
    .de_out     (win_de             ),
    .vs_out     (win_vs             )
);

//计算四个方向梯度
reg     [PWTH:0]        add_P1P3;
reg     [PWTH:0]        add_P4P5;
reg     [PWTH:0]        add_P6P8;

reg     [PWTH:0]        add_P1P6;
reg     [PWTH:0]        add_P2P7;
reg     [PWTH:0]        add_P3P8;

reg     [PWTH:0]        add_P3P6;

reg     [PWTH:0]        add_P1P8;

reg     [PWTH:0]        add_P4P7;
reg     [PWTH:0]        add_P2P5;
reg     [PWTH:0]        add_P5P7;
reg     [PWTH:0]        add_P2P4;

always @(posedge clkin)begin//delay 1*clkin
    add_P1P3        <=  win_data[0][0] + win_data[0][2];
    add_P4P5        <=  win_data[1][0] + win_data[1][2];
    add_P6P8        <=  win_data[2][0] + win_data[2][2];
    
    add_P1P6        <=  win_data[0][0] + win_data[2][0];
    add_P2P7        <=  win_data[0][1] + win_data[2][1];
    add_P3P8        <=  win_data[0][2] + win_data[2][2];
    
    add_P3P6        <=  win_data[0][2] + win_data[2][0];
    
    add_P1P8        <=  win_data[0][0] + win_data[2][2];

    add_P4P7        <=  win_data[1][0] + win_data[2][1];
    add_P2P5        <=  win_data[0][1] + win_data[1][2];
    add_P5P7        <=  win_data[1][2] + win_data[2][1];
    add_P2P4        <=  win_data[0][1] + win_data[1][0];
end

reg     signed  [PWTH+1:0]  out0_temp_0;
reg     signed  [PWTH+1:0]  out0_temp_1;

reg     signed  [PWTH+1:0]  out1_temp_0;
reg     signed  [PWTH+1:0]  out1_temp_1;

reg     signed  [PWTH+1:0]  out2_temp_0;
reg     signed  [PWTH+1:0]  out2_temp_1;

reg     signed  [PWTH+1:0]  out3_temp_0;
reg     signed  [PWTH+1:0]  out3_temp_1;

reg     [PWTH+1:0]      add_P1345;
reg     [PWTH+1:0]      add_P6827;

always @(posedge clkin)begin//delay 2*clkin
    win_data_r1     <=      win_data;
    win_data_r2     <=      win_data_r1;

    out0_temp_0     <=      $unsigned(add_P2P7) - $unsigned(add_P1P6);
    out0_temp_1     <=      $unsigned(add_P2P7) - $unsigned(add_P3P8);

    out1_temp_0     <=      $unsigned(add_P4P5) - $unsigned(add_P1P3);
    out1_temp_1     <=      $unsigned(add_P4P5) - $unsigned(add_P6P8);

    out2_temp_0     <=      $unsigned(add_P4P7) - $unsigned(add_P2P5);
    out2_temp_1     <=      $unsigned(add_P2P5) - $unsigned(add_P4P7);

    out3_temp_0     <=      $unsigned(add_P5P7) - $unsigned(add_P2P4);
    out3_temp_1     <=      $unsigned(add_P2P4) - $unsigned(add_P5P7);

    add_P1345       <=      add_P1P3 + add_P4P5;
    add_P6827       <=      add_P6P8 + add_P2P7;
end

reg     signed  [PWTH+1:0]  out0_0;
reg     signed  [PWTH+1:0]  out0_1;
reg     signed  [PWTH+1:0]  out1_0;
reg     signed  [PWTH+1:0]  out1_1;
reg     signed  [PWTH+1:0]  out2_0;
reg     signed  [PWTH+1:0]  out2_1;
reg     signed  [PWTH+1:0]  out3_0;
reg     signed  [PWTH+1:0]  out3_1;
reg             [PWTH+2:0]  add_sum;

always @(posedge clkin)begin//delay 3*clkin
    out0_0      <=      $signed({1'b0 , win_data_r2[1][0]}) + $signed(out0_temp_0[PWTH+1:1]);
    out0_1      <=      $signed({1'b0 , win_data_r2[1][2]}) + $signed(out0_temp_1[PWTH+1:1]);
    out1_0      <=      $signed({1'b0 , win_data_r2[0][1]}) + $signed(out1_temp_0[PWTH+1:1]);
    out1_1      <=      $signed({1'b0 , win_data_r2[2][1]}) + $signed(out1_temp_1[PWTH+1:1]);
    out2_0      <=      $signed({1'b0 , win_data_r2[1][2]}) + $signed(out2_temp_0[PWTH+1:1]);
    out2_1      <=      $signed({1'b0 , win_data_r2[2][0]}) + $signed(out2_temp_1[PWTH+1:1]);
    out3_0      <=      $signed({1'b0 , win_data_r2[0][0]}) + $signed(out3_temp_0[PWTH+1:1]);
    out3_1      <=      $signed({1'b0 , win_data_r2[2][2]}) + $signed(out3_temp_1[PWTH+1:1]);

    add_sum     <=      add_P1345 + add_P6827;
end

reg             [PWTH-1:0]  out0_A;
reg             [PWTH-1:0]  out0_B;
reg             [PWTH-1:0]  out1_A;
reg             [PWTH-1:0]  out1_B;
reg             [PWTH-1:0]  out2_A;
reg             [PWTH-1:0]  out2_B;
reg             [PWTH-1:0]  out3_A;
reg             [PWTH-1:0]  out3_B;
reg             [PWTH-1:0]  out4;

always @(posedge clkin)begin//delay 4*clkin
    out0_A      <=  (out0_0[PWTH+1]) ? {PWTH{1'b0}} : (out0_0[PWTH]) ? {PWTH{1'b1}} : out0_0[PWTH-1:0];
    out0_B      <=  (out0_1[PWTH+1]) ? {PWTH{1'b0}} : (out0_1[PWTH]) ? {PWTH{1'b1}} : out0_1[PWTH-1:0];
    out1_A      <=  (out1_0[PWTH+1]) ? {PWTH{1'b0}} : (out1_0[PWTH]) ? {PWTH{1'b1}} : out1_0[PWTH-1:0];
    out1_B      <=  (out1_1[PWTH+1]) ? {PWTH{1'b0}} : (out1_1[PWTH]) ? {PWTH{1'b1}} : out1_1[PWTH-1:0];
    out2_A      <=  (out2_0[PWTH+1]) ? {PWTH{1'b0}} : (out2_0[PWTH]) ? {PWTH{1'b1}} : out2_0[PWTH-1:0];
    out2_B      <=  (out2_1[PWTH+1]) ? {PWTH{1'b0}} : (out2_1[PWTH]) ? {PWTH{1'b1}} : out2_1[PWTH-1:0];
    out3_A      <=  (out3_0[PWTH+1]) ? {PWTH{1'b0}} : (out3_0[PWTH]) ? {PWTH{1'b1}} : out3_0[PWTH-1:0];
    out3_B      <=  (out3_1[PWTH+1]) ? {PWTH{1'b0}} : (out3_1[PWTH]) ? {PWTH{1'b1}} : out3_1[PWTH-1:0];
    out4        <=  add_sum[PWTH+2:3];
end

(* preserve *)reg     [PWTH-1:0]      add_Pc;
(* preserve *)reg     [PWTH-1:0]      sub_Pc;

always @(posedge clkin)begin//delay 1*clkin
    add_Pc  <= win_data[1][1] + ((40*(2**PWTH))/256);
    sub_Pc  <= win_data[1][1] - ((30*(2**PWTH))/256);
end

reg                 flag_Pc_0;
reg                 flag_P1_0;
reg                 flag_P2_0;
reg                 flag_P3_0;
reg                 flag_P4_0;
reg                 flag_P5_0;
reg                 flag_P6_0;
reg                 flag_P7_0;
reg                 flag_P8_0;

reg                 flag_Pc_1;
reg                 flag_P1_1;
reg                 flag_P2_1;
reg                 flag_P3_1;
reg                 flag_P4_1;
reg                 flag_P5_1;
reg                 flag_P6_1;
reg                 flag_P7_1;
reg                 flag_P8_1;

always @(posedge clkin)begin//delay 2*clkin
    if(win_data_r1[1][1] < ((15*(2**PWTH))/256))begin
        flag_Pc_0       <=      1'b1;
    end else begin
        flag_Pc_0       <=      1'b0;
    end

    if(win_data_r1[0][0] > add_Pc)begin
        flag_P1_0       <=      1'b1;
    end else begin
        flag_P1_0       <=      1'b0;
    end

    if(win_data_r1[0][1] > add_Pc)begin
        flag_P2_0       <=      1'b1;
    end else begin
        flag_P2_0       <=      1'b0;
    end

    if(win_data_r1[0][2] > add_Pc)begin
        flag_P3_0       <=      1'b1;
    end else begin
        flag_P3_0       <=      1'b0;
    end

    if(win_data_r1[1][0] > add_Pc)begin
        flag_P4_0       <=      1'b1;
    end else begin
        flag_P4_0       <=      1'b0;
    end

    if(win_data_r1[1][2] > add_Pc)begin
        flag_P5_0       <=      1'b1;
    end else begin
        flag_P5_0       <=      1'b0;
    end

    if(win_data_r1[2][0] > add_Pc)begin
        flag_P6_0       <=      1'b1;
    end else begin
        flag_P6_0       <=      1'b0;
    end

    if(win_data_r1[2][1] > add_Pc)begin
        flag_P7_0       <=      1'b1;
    end else begin
        flag_P7_0       <=      1'b0;
    end

    if(win_data_r1[2][2] > add_Pc)begin
        flag_P8_0       <=      1'b1;
    end else begin
        flag_P8_0       <=      1'b0;
    end

    if(win_data_r1[1][1] > ((230*(2**PWTH))/256))begin
        flag_Pc_1       <=      1'b1;
    end else begin
        flag_Pc_1       <=      1'b0;
    end

    if(win_data_r1[0][0] < sub_Pc)begin
        flag_P1_1       <=      1'b1;
    end else begin
        flag_P1_1       <=      1'b0;
    end

    if(win_data_r1[0][1] < sub_Pc)begin
        flag_P2_1       <=      1'b1;
    end else begin
        flag_P2_1       <=      1'b0;
    end

    if(win_data_r1[0][2] < sub_Pc)begin
        flag_P3_1       <=      1'b1;
    end else begin
        flag_P3_1       <=      1'b0;
    end

    if(win_data_r1[1][0] < sub_Pc)begin
        flag_P4_1       <=      1'b1;
    end else begin
        flag_P4_1       <=      1'b0;
    end

    if(win_data_r1[1][2] < sub_Pc)begin
        flag_P5_1       <=      1'b1;
    end else begin
        flag_P5_1       <=      1'b0;
    end

    if(win_data_r1[2][0] < sub_Pc)begin
        flag_P6_1       <=      1'b1;
    end else begin
        flag_P6_1       <=      1'b0;
    end

    if(win_data_r1[2][1] < sub_Pc)begin
        flag_P7_1       <=      1'b1;
    end else begin
        flag_P7_1       <=      1'b0;
    end

    if(win_data_r1[2][2] < sub_Pc)begin
        flag_P8_1       <=      1'b1;
    end else begin
        flag_P8_1       <=      1'b0;
    end
end

reg         [PWTH-1:0]          sub_P4Pc;
reg         [PWTH-1:0]          sub_PcP5;
reg         [PWTH-1:0]          sub_P2Pc;
reg         [PWTH-1:0]          sub_PcP7;
reg         [PWTH-1:0]          sub_P3Pc;
reg         [PWTH-1:0]          sub_PcP6;
reg         [PWTH-1:0]          sub_P1Pc;
reg         [PWTH-1:0]          sub_PcP8;

always @(posedge clkin)begin//delay 1*clkin
    sub_P4Pc    <=      (win_data[1][0] >= win_data[1][1]) ? (win_data[1][0] - win_data[1][1]) : (win_data[1][1] - win_data[1][0]);
    sub_PcP5    <=      (win_data[1][2] >= win_data[1][1]) ? (win_data[1][2] - win_data[1][1]) : (win_data[1][1] - win_data[1][2]);
    sub_P2Pc    <=      (win_data[0][1] >= win_data[1][1]) ? (win_data[0][1] - win_data[1][1]) : (win_data[1][1] - win_data[0][1]);
    sub_PcP7    <=      (win_data[2][1] >= win_data[1][1]) ? (win_data[2][1] - win_data[1][1]) : (win_data[1][1] - win_data[2][1]);
    sub_P3Pc    <=      (win_data[0][2] >= win_data[1][1]) ? (win_data[0][2] - win_data[1][1]) : (win_data[1][1] - win_data[0][2]);
    sub_PcP6    <=      (win_data[2][0] >= win_data[1][1]) ? (win_data[2][0] - win_data[1][1]) : (win_data[1][1] - win_data[2][0]);
    sub_P1Pc    <=      (win_data[0][0] >= win_data[1][1]) ? (win_data[0][0] - win_data[1][1]) : (win_data[1][1] - win_data[0][0]);
    sub_PcP8    <=      (win_data[2][2] >= win_data[1][1]) ? (win_data[2][2] - win_data[1][1]) : (win_data[1][1] - win_data[2][2]);
end

reg                             flag_0;
reg                             flag_1;
reg                             flag_2;
reg                             flag_3;

always @(posedge clkin)begin//delay 2*clkin
    if(sub_P4Pc < sub_PcP5)begin
        flag_0      <=      1'b1;
    end else begin
        flag_0      <=      1'b0;
    end

    if(sub_P2Pc < sub_PcP7)begin
        flag_1      <=      1'b1;
    end else begin
        flag_1      <=      1'b0;
    end

    if(sub_P3Pc < sub_PcP6)begin
        flag_2      <=      1'b1;
    end else begin
        flag_2      <=      1'b0;
    end

    if(sub_P1Pc < sub_PcP8)begin
        flag_3      <=      1'b1;
    end else begin
        flag_3      <=      1'b0;
    end
end


reg     [PWTH:0]        P2_2;
reg     [PWTH:0]        Pc_2;
reg     [PWTH:0]        P7_2;
reg     [PWTH:0]        P4_2;
reg     [PWTH:0]        P5_2;

always @(posedge clkin)begin//delay 1*clkin
    P2_2        <=      {win_data[0][1] , 1'b0};
    Pc_2        <=      {win_data[1][1] , 1'b0};
    P7_2        <=      {win_data[2][1] , 1'b0};
    P4_2        <=      {win_data[1][0] , 1'b0};
    P5_2        <=      {win_data[1][2] , 1'b0};
end

reg signed  [PWTH:0]    sub_P4P2;
reg signed  [PWTH:0]    sub_P7P5;
reg signed  [PWTH:0]    sub_P2P5;
reg signed  [PWTH:0]    sub_P7P4;

always @(posedge clkin)begin//delay 1*clkin
    sub_P4P2    <=      $unsigned(win_data[1][0]) - $unsigned(win_data[0][1]);
    sub_P7P5    <=      $unsigned(win_data[2][1]) - $unsigned(win_data[1][2]);
    sub_P2P5    <=      $unsigned(win_data[0][1]) - $unsigned(win_data[1][2]);
    sub_P7P4    <=      $unsigned(win_data[2][1]) - $unsigned(win_data[1][0]);
end

reg                 flag_pad;


always @(posedge clkin)begin//delay 3*clkin
    flag_pad        <=      ((flag_Pc_0 & flag_P1_0 & flag_P2_0 & flag_P3_0 & flag_P4_0 & flag_P5_0 & flag_P6_0 & flag_P7_0 & flag_P8_0) | 
                            (flag_Pc_1 & flag_P1_1 & flag_P2_1 & flag_P3_1 & flag_P4_1 & flag_P5_1 & flag_P6_1 & flag_P7_1 & flag_P8_1));
end

reg signed  [PWTH+1:0]  Dh1;
reg signed  [PWTH+1:0]  Dh2;
reg signed  [PWTH+1:0]  Dh3;
reg signed  [PWTH+1:0]  Dv1;
reg signed  [PWTH+1:0]  Dv2;
reg signed  [PWTH+1:0]  Dv3;
reg signed  [PWTH+1:0]  D45_1;
reg signed  [PWTH+1:0]  D45_2;
reg signed  [PWTH+1:0]  D45_3;
reg signed  [PWTH+1:0]  D135_1;
reg signed  [PWTH+1:0]  D135_2;
reg signed  [PWTH+1:0]  D135_3;

always @(posedge clkin)begin//delay 2*clkin
    Dh1     <=  $unsigned(add_P1P3) - $unsigned(P2_2);
    Dh2     <=  $unsigned(add_P4P5) - $unsigned(Pc_2);
    Dh3     <=  $unsigned(add_P6P8) - $unsigned(P7_2);
    
    Dv1     <=  $unsigned(add_P1P6) - $unsigned(P4_2);
    Dv2     <=  $unsigned(add_P2P7) - $unsigned(Pc_2);
    Dv3     <=  $unsigned(add_P3P8) - $unsigned(P5_2);
    
    D45_1   <=  {sub_P4P2 , 1'b0};
    D45_2   <=  $unsigned(add_P3P6) - $unsigned(Pc_2);
    D45_3   <=  {sub_P7P5 , 1'b0};
    
    D135_1  <=  {sub_P2P5 , 1'b0};
    D135_2  <=  $unsigned(add_P1P8) - $unsigned(Pc_2);
    D135_3  <=  {sub_P7P4 , 1'b0};
end

reg         [PWTH:0]    abs_Dh1;
reg         [PWTH:0]    abs_Dh2;
reg         [PWTH:0]    abs_Dh3;
reg         [PWTH:0]    abs_Dv1;
reg         [PWTH:0]    abs_Dv2;
reg         [PWTH:0]    abs_Dv3;
reg         [PWTH:0]    abs_D45_1;
reg         [PWTH:0]    abs_D45_2;
reg         [PWTH:0]    abs_D45_3;
reg         [PWTH:0]    abs_D135_1;
reg         [PWTH:0]    abs_D135_2;
reg         [PWTH:0]    abs_D135_3;

always @(posedge clkin)begin//delay 3*clkin
    abs_Dh1     <=      (Dh1[PWTH+1]) ? ((~Dh1) + 1'd1) : Dh1[PWTH:0];
    abs_Dh2     <=      (Dh2[PWTH+1]) ? ((~Dh2) + 1'd1) : Dh2[PWTH:0];
    abs_Dh3     <=      (Dh3[PWTH+1]) ? ((~Dh3) + 1'd1) : Dh3[PWTH:0];
    
    abs_Dv1     <=      (Dv1[PWTH+1]) ? ((~Dv1) + 1'd1) : Dv1[PWTH:0];
    abs_Dv2     <=      (Dv2[PWTH+1]) ? ((~Dv2) + 1'd1) : Dv2[PWTH:0];
    abs_Dv3     <=      (Dv3[PWTH+1]) ? ((~Dv3) + 1'd1) : Dv3[PWTH:0];
    
    abs_D45_1   <=      (D45_1[PWTH+1]) ? ((~D45_1) + 1'd1) : D45_1[PWTH:0];
    abs_D45_2   <=      (D45_2[PWTH+1]) ? ((~D45_2) + 1'd1) : D45_2[PWTH:0];
    abs_D45_3   <=      (D45_3[PWTH+1]) ? ((~D45_3) + 1'd1) : D45_3[PWTH:0];
    
    abs_D135_1  <=      (D135_1[PWTH+1]) ? ((~D135_1) + 1'd1) : D135_1[PWTH:0];
    abs_D135_2  <=      (D135_2[PWTH+1]) ? ((~D135_2) + 1'd1) : D135_2[PWTH:0];
    abs_D135_3  <=      (D135_3[PWTH+1]) ? ((~D135_3) + 1'd1) : D135_3[PWTH:0];
end

reg         [PWTH:0]    abs_Dh2_r1;
reg         [PWTH:0]    abs_Dv2_r1;
reg         [PWTH:0]    abs_D45_2_r1;
reg         [PWTH:0]    abs_D135_2_r1;

reg         [PWTH+1:0]  add_Dh1_Dh3;
reg         [PWTH+1:0]  add_Dv1_Dv3;
reg         [PWTH+1:0]  add_D45_13;
reg         [PWTH+1:0]  add_D135_13;

reg         [PWTH:0]    sub_D135_12;
reg         [PWTH:0]    sub_D135_13;
reg         [PWTH:0]    sub_D135_23;

reg         [PWTH:0]    sub_D45_12;
reg         [PWTH:0]    sub_D45_13;
reg         [PWTH:0]    sub_D45_23;

always @(posedge clkin)begin//delay 4*clkin
    abs_Dh2_r1      <=  abs_Dh2;
    abs_Dv2_r1      <=  abs_Dv2;
    abs_D45_2_r1    <=  abs_D45_2;
    abs_D135_2_r1   <=  abs_D135_2;

    add_Dh1_Dh3     <=  abs_Dh1 + abs_Dh3;
    add_Dv1_Dv3     <=  abs_Dv1 + abs_Dv3;
    add_D45_13      <=  abs_D45_1 + abs_D45_3;
    add_D135_13     <=  abs_D135_1 + abs_D135_3;

    sub_D135_12     <=  (abs_D135_1 >= abs_D135_2) ? (abs_D135_1 - abs_D135_2) : (abs_D135_2 - abs_D135_1);
    sub_D135_13     <=  (abs_D135_1 >= abs_D135_3) ? (abs_D135_1 - abs_D135_3) : (abs_D135_3 - abs_D135_1);
    sub_D135_23     <=  (abs_D135_2 >= abs_D135_3) ? (abs_D135_2 - abs_D135_3) : (abs_D135_3 - abs_D135_2);

    sub_D45_12      <=  (abs_D45_1 >= abs_D45_2) ? (abs_D45_1 - abs_D45_2) : (abs_D45_2 - abs_D45_1);
    sub_D45_13      <=  (abs_D45_1 >= abs_D45_3) ? (abs_D45_1 - abs_D45_3) : (abs_D45_3 - abs_D45_1);
    sub_D45_23      <=  (abs_D45_2 >= abs_D45_3) ? (abs_D45_2 - abs_D45_3) : (abs_D45_3 - abs_D45_2);
end

reg         [PWTH:0]    abs_Dh2_r2;
reg         [PWTH:0]    abs_Dv2_r2;     
reg         [PWTH:0]    abs_D45_2_r2;
reg         [PWTH:0]    abs_D135_2_r2;

reg         [PWTH+3:0]  add_Dh13_4;
reg         [PWTH+3:0]  add_Dv13_4;
reg         [PWTH+3:0]  add_D45_13_3;
reg         [PWTH+3:0]  add_D135_13_3;

reg         [PWTH+1:0]  add_D135_12_13;
reg         [PWTH:0]    add_D135_23_r1;

reg         [PWTH+1:0]  add_D45_12_13;
reg         [PWTH:0]    add_D45_23_r1;

always @(posedge clkin)begin//delay 5*clkin
    abs_Dh2_r2      <=      abs_Dh2_r1;
    abs_Dv2_r2      <=      abs_Dv2_r1;
    abs_D45_2_r2    <=      abs_D45_2_r1;
    abs_D135_2_r2   <=      abs_D135_2_r1;

    add_Dh13_4      <=      add_Dh1_Dh3 << 2;
    add_Dv13_4      <=      add_Dv1_Dv3 << 2;
    add_D45_13_3    <=      (add_D45_13 << 1) + add_D45_13;
    add_D135_13_3   <=      (add_D135_13 << 1) + add_D135_13;


    add_D135_12_13  <=      sub_D135_12 + sub_D135_13;
    add_D135_23_r1  <=      sub_D135_23;

    add_D45_12_13   <=      sub_D45_12 + sub_D45_13;
    add_D45_23_r1   <=      sub_D45_23;
end

reg                     flag_Dh;
reg                     flag_Dv;

reg         [PWTH+2:0]  D135_sum;
reg         [PWTH+2:0]  D45_sum;
reg                     compare_0;
reg                     compare_1;

always @(posedge clkin)begin//delay 6*clkin
    if(abs_Dh2_r2 > add_Dh13_4)begin
        flag_Dh     <=  1'b1;
    end else begin
        flag_Dh     <=  1'b0;
    end

    if(abs_Dv2_r2 > add_Dv13_4)begin
        flag_Dv     <=  1'b1;
    end else begin
        flag_Dv     <=  1'b0;
    end

    if(abs_D45_2_r2 > add_D45_13_3)begin
        compare_0   <=  1'b1;
    end else begin
        compare_0   <=  1'b0;
    end

    if(abs_D135_2_r2 > add_D135_13_3)begin
        compare_1   <=  1'b1;
    end else begin
        compare_1   <=  1'b0;
    end

    D135_sum        <=  add_D135_12_13 + add_D135_23_r1;
    D45_sum         <=  add_D45_12_13 + add_D45_23_r1;
end

reg                 use_flag_Dh;
reg                 use_flag_Dv;
reg                 use_flag_45;
reg                 use_flag_135;
reg                 use_flag_pad;
reg                 flag_pad_r1;
reg                 flag_pad_r2;
reg                 flag_pad_r3;
reg                 flag_pad_r4;
reg                 flag_Dh_r1;
reg                 flag_Dv_r1;
reg                 flag_45_temp;
reg                 flag_135_temp;

always @(posedge clkin)begin//delay 8*clkin
    flag_Dh_r1          <=      flag_Dh;
    flag_Dv_r1          <=      flag_Dv;
        
    use_flag_Dh         <=      flag_Dh_r1;
    use_flag_Dv         <=      flag_Dv_r1;

    if((D135_sum < ((100*(2**PWTH))/256)) & compare_0 & compare_1)begin
        flag_45_temp    <=      1'b1;
    end else if((D135_sum >= ((100*(2**PWTH))/256)) & compare_0)begin
        flag_45_temp    <=      1'b1;
    end else begin
        flag_45_temp    <=      1'b0;
    end
    
    use_flag_45         <=      flag_45_temp;

    if((D45_sum < ((100*(2**PWTH))/256)) & compare_0 & compare_1)begin
        flag_135_temp   <=      1'b1;
    end else if((D45_sum >= ((100*(2**PWTH))/256)) & compare_1)begin
        flag_135_temp   <=      1'b1;
    end else begin
        flag_135_temp   <=      1'b0;
    end
    
    use_flag_135        <=      flag_135_temp;

    flag_pad_r1     <=      flag_pad;          
    flag_pad_r2     <=      flag_pad_r1;                   
    flag_pad_r3     <=      flag_pad_r2;                   
    flag_pad_r4     <=      flag_pad_r3;                                     
    use_flag_pad    <=      flag_pad_r4;                   
end

reg         [PWTH:0]    median_Dh;
reg         [PWTH:0]    median_Dv;
reg         [PWTH:0]    median_D45;
reg         [PWTH:0]    median_D135;

reg                     median_Dh_flag0;
reg                     median_Dh_flag1;
reg                     median_Dh_flag2;
reg                     median_Dh_flag3;

reg                     median_Dv_flag0;
reg                     median_Dv_flag1;
reg                     median_Dv_flag2;
reg                     median_Dv_flag3;

reg                     median_D45_flag0;
reg                     median_D45_flag1;
reg                     median_D45_flag2;
reg                     median_D45_flag3;

reg                     median_D135_flag0;
reg                     median_D135_flag1;
reg                     median_D135_flag2;
reg                     median_D135_flag3;

always @(posedge clkin)begin//delay 4*clkin
    if(abs_Dh2 <= abs_Dh1)begin
        median_Dh_flag0     <=      1'b1;
    end else begin
        median_Dh_flag0     <=      1'b0;
    end
    
    if(abs_Dh2 >= abs_Dh3)begin
        median_Dh_flag1     <=      1'b1;
    end else begin
        median_Dh_flag1     <=      1'b0;
    end
    
    if(abs_Dh1 <= abs_Dh2)begin
        median_Dh_flag2     <=      1'b1;
    end else begin
        median_Dh_flag2     <=      1'b0;
    end
    
    if(abs_Dh1 >= abs_Dh3)begin
        median_Dh_flag3     <=      1'b1;
    end else begin
        median_Dh_flag3     <=      1'b0;
    end
    
    if(abs_Dv2 <= abs_Dv1)begin
        median_Dv_flag0     <=      1'b1;
    end else begin
        median_Dv_flag0     <=      1'b0;
    end
    
    if(abs_Dv2 >= abs_Dv3)begin
        median_Dv_flag1     <=      1'b1;
    end else begin
        median_Dv_flag1     <=      1'b0;
    end
    
    if(abs_Dv1 <= abs_Dv2)begin
        median_Dv_flag2     <=      1'b1;
    end else begin
        median_Dv_flag2     <=      1'b0;
    end
    
    if(abs_Dv1 >= abs_Dv3)begin
        median_Dv_flag3     <=      1'b1;
    end else begin
        median_Dv_flag3     <=      1'b0;
    end
    
    if(abs_D45_2 <= abs_D45_1)begin
        median_D45_flag0    <=      1'b1;
    end else begin
        median_D45_flag0    <=      1'b0;
    end
    
    if(abs_D45_2 >= abs_D45_3)begin
        median_D45_flag1    <=      1'b1;
    end else begin
        median_D45_flag1    <=      1'b0;
    end
    
    if(abs_D45_1 <= abs_D45_2)begin
        median_D45_flag2    <=      1'b1;
    end else begin
        median_D45_flag2    <=      1'b0;
    end
    
    if(abs_D45_1 >= abs_D45_3)begin
        median_D45_flag3    <=      1'b1;
    end else begin
        median_D45_flag3    <=      1'b0;
    end
    
    if(abs_D135_2 <= abs_D135_1)begin
        median_D135_flag0   <=      1'b1;
    end else begin
        median_D135_flag0   <=      1'b0;
    end
    
    if(abs_D135_2 >= abs_D135_3)begin
        median_D135_flag1   <=      1'b1;
    end else begin
        median_D135_flag1   <=      1'b0;
    end
    
    if(abs_D135_1 <= abs_D135_2)begin
        median_D135_flag2   <=      1'b1;
    end else begin
        median_D135_flag2   <=      1'b0;
    end
    
    if(abs_D135_1 >= abs_D135_3)begin
        median_D135_flag3   <=      1'b1;
    end else begin
        median_D135_flag3   <=      1'b0;
    end
end

always @(posedge clkin)begin//delay 5*clkin
    if(median_Dh_flag0 ~^ median_Dh_flag1)begin
        median_Dh       <=      abs_Dh2;
    end else if(median_Dh_flag2 ~^ median_Dh_flag3)begin
        median_Dh       <=      abs_Dh1;
    end else begin
        median_Dh       <=      abs_Dh3;
    end
    
    if(median_Dv_flag0 ~^ median_Dv_flag1)begin
        median_Dv       <=      abs_Dv2;
    end else if(median_Dv_flag2 ~^ median_Dv_flag3)begin
        median_Dv       <=      abs_Dv1;
    end else begin
        median_Dv       <=      abs_Dv3;
    end

    if(median_D45_flag0 ~^ median_D45_flag1)begin
        median_D45      <=      abs_D45_2;
    end else if(median_D45_flag2 ~^ median_D45_flag3)begin
        median_D45      <=      abs_D45_1;
    end else begin
        median_D45      <=      abs_D45_3;
    end

    if(median_D135_flag0 ~^ median_D135_flag1)begin
        median_D135     <=      abs_D135_2;
    end else if(median_D135_flag2 ~^ median_D135_flag3)begin
        median_D135     <=      abs_D135_1;
    end else begin
        median_D135     <=      abs_D135_3;
    end
end

reg                         min_Dh_flag1;
reg                         min_Dh_flag2;
reg                         min_Dh_flag3;

reg                         min_Dv_flag1;
reg                         min_Dv_flag2;
reg                         min_Dv_flag3;

reg                         min_D45_flag1;
reg                         min_D45_flag2;
reg                         min_D45_flag3;

always @(posedge clkin)begin//delay 6*clkin
    if(median_Dh <= median_Dv)begin
        min_Dh_flag1        <=      1'b1;
    end else begin
        min_Dh_flag1        <=      1'b0;
    end
    
    if(median_Dh <= median_D45)begin
        min_Dh_flag2        <=      1'b1;
    end else begin
        min_Dh_flag2        <=      1'b0;
    end
    
    if(median_Dh <= median_D135)begin
        min_Dh_flag3        <=      1'b1;
    end else begin
        min_Dh_flag3        <=      1'b0;
    end
    
    if(median_Dv <= median_Dh)begin
        min_Dv_flag1        <=      1'b1;
    end else begin
        min_Dv_flag1        <=      1'b0;
    end
    
    if(median_Dv <= median_D45)begin
        min_Dv_flag2        <=      1'b1;
    end else begin
        min_Dv_flag2        <=      1'b0;
    end
    
    if(median_Dv <= median_D135)begin
        min_Dv_flag3        <=      1'b1;
    end else begin
        min_Dv_flag3        <=      1'b0;
    end
    
    if(median_D45 <= median_Dh)begin
        min_D45_flag1       <=      1'b1;
    end else begin
        min_D45_flag1       <=      1'b0;
    end
    
    if(median_D45 <= median_Dv)begin
        min_D45_flag2       <=      1'b1;
    end else begin
        min_D45_flag2       <=      1'b0;
    end
    
    if(median_D45 <= median_D135)begin
        min_D45_flag3       <=      1'b1;
    end else begin
        min_D45_flag3       <=      1'b0;
    end
end

reg                     mux_min1;
reg                     mux_min2;
reg                     mux_min3;

always @(posedge clkin)begin//delay 7*clkin
    mux_min1        <=      min_Dh_flag1 & min_Dh_flag2 & min_Dh_flag3;
    mux_min2        <=      min_Dv_flag1 & min_Dv_flag2 & min_Dv_flag3;
    mux_min3        <=      min_D45_flag1 & min_D45_flag2 & min_D45_flag3;
end

reg        [1:0]        use_min_grad;

always @(posedge clkin)begin//delay 8*clkin
    if(mux_min1)begin
        use_min_grad        <=      2'd0;
    end else if(mux_min2)begin
        use_min_grad        <=      2'd1;
    end else if(mux_min3)begin
        use_min_grad        <=      2'd2;
    end else begin
        use_min_grad        <=      2'd3;
    end
end

reg         [2:0]       bad_mux;
reg                     flag_0_r1;
reg                     flag_0_r2;
reg                     flag_0_r3;
reg                     flag_0_r4;
reg                     flag_0_r5;
reg                     flag_0_r6;

reg                     flag_1_r1;
reg                     flag_1_r2;
reg                     flag_1_r3;
reg                     flag_1_r4;
reg                     flag_1_r5;
reg                     flag_1_r6;

reg                     flag_2_r1;
reg                     flag_2_r2;
reg                     flag_2_r3;
reg                     flag_2_r4;
reg                     flag_2_r5;
reg                     flag_2_r6;

reg                     flag_3_r1;
reg                     flag_3_r2;
reg                     flag_3_r3;
reg                     flag_3_r4;
reg                     flag_3_r5;
reg                     flag_3_r6;

reg                     use_flag0;
reg                     use_flag1;
reg                     use_flag2;
reg                     use_flag3;

reg             [PWTH-1:0]  out0_A_r1;
reg             [PWTH-1:0]  out0_B_r1;
reg             [PWTH-1:0]  out1_A_r1;
reg             [PWTH-1:0]  out1_B_r1;
reg             [PWTH-1:0]  out2_A_r1;
reg             [PWTH-1:0]  out2_B_r1;
reg             [PWTH-1:0]  out3_A_r1;
reg             [PWTH-1:0]  out3_B_r1;
reg             [PWTH-1:0]  out4_r1;

reg             [PWTH-1:0]  out0_A_r2;
reg             [PWTH-1:0]  out0_B_r2;
reg             [PWTH-1:0]  out1_A_r2;
reg             [PWTH-1:0]  out1_B_r2;
reg             [PWTH-1:0]  out2_A_r2;
reg             [PWTH-1:0]  out2_B_r2;
reg             [PWTH-1:0]  out3_A_r2;
reg             [PWTH-1:0]  out3_B_r2;
reg             [PWTH-1:0]  out4_r2;

reg             [PWTH-1:0]  out0_A_r3;
reg             [PWTH-1:0]  out0_B_r3;
reg             [PWTH-1:0]  out1_A_r3;
reg             [PWTH-1:0]  out1_B_r3;
reg             [PWTH-1:0]  out2_A_r3;
reg             [PWTH-1:0]  out2_B_r3;
reg             [PWTH-1:0]  out3_A_r3;
reg             [PWTH-1:0]  out3_B_r3;
reg             [PWTH-1:0]  out4_r3;

reg             [PWTH-1:0]  out0_A_r4;
reg             [PWTH-1:0]  out0_B_r4;
reg             [PWTH-1:0]  out1_A_r4;
reg             [PWTH-1:0]  out1_B_r4;
reg             [PWTH-1:0]  out2_A_r4;
reg             [PWTH-1:0]  out2_B_r4;
reg             [PWTH-1:0]  out3_A_r4;
reg             [PWTH-1:0]  out3_B_r4;
reg             [PWTH-1:0]  out4_r4;

reg             [PWTH-1:0]  use_out0_A;
reg             [PWTH-1:0]  use_out0_B;
reg             [PWTH-1:0]  use_out1_A;
reg             [PWTH-1:0]  use_out1_B;
reg             [PWTH-1:0]  use_out2_A;
reg             [PWTH-1:0]  use_out2_B;
reg             [PWTH-1:0]  use_out3_A;
reg             [PWTH-1:0]  use_out3_B;
reg             [PWTH-1:0]  use_out4;

reg             [PWTH-1:0]  Pc_r1;
reg             [PWTH-1:0]  Pc_r2;
reg             [PWTH-1:0]  Pc_r3;
reg             [PWTH-1:0]  Pc_r4;
reg             [PWTH-1:0]  Pc_r5;
reg             [PWTH-1:0]  Pc_r6;
reg             [PWTH-1:0]  Pc_r7;

always @(posedge clkin)begin//delay 9*clkin
    flag_0_r1       <=      flag_0;
    flag_0_r2       <=      flag_0_r1;
    flag_0_r3       <=      flag_0_r2;
    flag_0_r4       <=      flag_0_r3;
    flag_0_r5       <=      flag_0_r4;
    flag_0_r6       <=      flag_0_r5;
    use_flag0       <=      flag_0_r6;

    flag_1_r1       <=      flag_1;
    flag_1_r2       <=      flag_1_r1;
    flag_1_r3       <=      flag_1_r2;
    flag_1_r4       <=      flag_1_r3;
    flag_1_r5       <=      flag_1_r4;
    flag_1_r6       <=      flag_1_r5;
    use_flag1       <=      flag_1_r6;

    flag_2_r1       <=      flag_2;
    flag_2_r2       <=      flag_2_r1;
    flag_2_r3       <=      flag_2_r2;
    flag_2_r4       <=      flag_2_r3;
    flag_2_r5       <=      flag_2_r4;
    flag_2_r6       <=      flag_2_r5;
    use_flag2       <=      flag_2_r6;

    flag_3_r1       <=      flag_3;
    flag_3_r2       <=      flag_3_r1;
    flag_3_r3       <=      flag_3_r2;
    flag_3_r4       <=      flag_3_r3;
    flag_3_r5       <=      flag_3_r4;
    flag_3_r6       <=      flag_3_r5;
    use_flag3       <=      flag_3_r6;

    out0_A_r1       <=      out0_A;
    out0_B_r1       <=      out0_B;
    out1_A_r1       <=      out1_A;
    out1_B_r1       <=      out1_B;
    out2_A_r1       <=      out2_A;
    out2_B_r1       <=      out2_B;
    out3_A_r1       <=      out3_A;
    out3_B_r1       <=      out3_B;

    out0_A_r2       <=      out0_A_r1;
    out0_B_r2       <=      out0_B_r1;
    out1_A_r2       <=      out1_A_r1;
    out1_B_r2       <=      out1_B_r1;
    out2_A_r2       <=      out2_A_r1;
    out2_B_r2       <=      out2_B_r1;
    out3_A_r2       <=      out3_A_r1;
    out3_B_r2       <=      out3_B_r1;

    out0_A_r3       <=      out0_A_r2;
    out0_B_r3       <=      out0_B_r2;
    out1_A_r3       <=      out1_A_r2;
    out1_B_r3       <=      out1_B_r2;
    out2_A_r3       <=      out2_A_r2;
    out2_B_r3       <=      out2_B_r2;
    out3_A_r3       <=      out3_A_r2;
    out3_B_r3       <=      out3_B_r2;

    out0_A_r4       <=      out0_A_r3;
    out0_B_r4       <=      out0_B_r3;
    out1_A_r4       <=      out1_A_r3;
    out1_B_r4       <=      out1_B_r3;
    out2_A_r4       <=      out2_A_r3;
    out2_B_r4       <=      out2_B_r3;
    out3_A_r4       <=      out3_A_r3;
    out3_B_r4       <=      out3_B_r3;
    
    use_out0_A      <=      out0_A_r4;
    use_out0_B      <=      out0_B_r4;
    use_out1_A      <=      out1_A_r4;
    use_out1_B      <=      out1_B_r4;
    use_out2_A      <=      out2_A_r4;
    use_out2_B      <=      out2_B_r4;
    use_out3_A      <=      out3_A_r4;
    use_out3_B      <=      out3_B_r4;

    out4_r1         <=      out4;
    out4_r2         <=      out4_r1;
    out4_r3         <=      out4_r2;
    out4_r4         <=      out4_r3;
    use_out4        <=      out4_r4;

    Pc_r1           <=      win_data_r2[1][1];
    Pc_r2           <=      Pc_r1;
    Pc_r3           <=      Pc_r2;
    Pc_r4           <=      Pc_r3;
    Pc_r5           <=      Pc_r4;
    Pc_r6           <=      Pc_r5;
    Pc_r7           <=      Pc_r6;
end

always @(posedge clkin)begin//delay 9*clkin
    if(use_min_grad == 2'd0 & use_flag_Dh)begin
        bad_mux     <=      3'd1;
    end else if(use_min_grad == 2'd1 & use_flag_Dv)begin
        bad_mux     <=      3'd2;
    end else if(use_min_grad == 2'd2 & use_flag_45)begin
        bad_mux     <=      3'd3;
    end else if(use_min_grad == 2'd3 & use_flag_135)begin
        bad_mux     <=      3'd4;
    end else if(use_flag_pad)begin
        bad_mux     <=      3'd5;
    end else begin
        bad_mux     <=      3'd0;
    end
end

reg         [PWTH-1:0]  dout_tmp;
//预计算
reg         [PWTH-1:0]  bad_data1;
reg         [PWTH-1:0]  bad_data2;
reg         [PWTH-1:0]  bad_data3;
reg         [PWTH-1:0]  bad_data4;

always @(*)begin
    bad_data1   =   (use_flag0) ? use_out0_A : use_out0_B;
    bad_data2   =   (use_flag1) ? use_out1_A : use_out1_B;
    bad_data3   =   (use_flag2) ? use_out2_A : use_out2_B;
    bad_data4   =   (use_flag3) ? use_out3_A : use_out3_B;
end

always @(posedge clkin)begin//delay 10*clkin
    case(bad_mux)
        3'd0    :   dout_tmp    <=  Pc_r7;
        3'd1    :   dout_tmp    <=  bad_data1;
        3'd2    :   dout_tmp    <=  bad_data2;
        3'd3    :   dout_tmp    <=  bad_data3;
        3'd4    :   dout_tmp    <=  bad_data4;
        3'd5    :   dout_tmp    <=  use_out4;
        default :   dout_tmp    <=  Pc_r7;
    endcase
end

reg     [9:0]       de , vs;

always @(posedge clkin)begin//delay 11*clkin
    dout        <=      dout_tmp;

    if(rst_n == 1'b0)begin
        de_out  <=      1'b0;
    end else begin
        de_out  <=      de[9];
    end
    vs_out      <=      vs[9];

    de          <=      {de[8:0] , win_de};
    vs          <=      {vs[8:0] , win_vs};
end

endmodule