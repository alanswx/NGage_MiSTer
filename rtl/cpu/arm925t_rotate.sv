// SPDX-License-Identifier: GPL-3.0-or-later
// One 32-bit ROR network, with parallel masks/fill/carry for all ARM shifts.
// o_preserve lets A use its ordered flags instead of sending A flags through S.
// o_rrx lets A insert its latest C into bit 31 after the S/A boundary.
// PRE_ROT: i_rot is the rotate amount, already negated for LSL by the
// stage before (SHIFT_PRE); no adder precedes the rotation.
module arm925t_rotate  (
    input logic [31:0] i_value,
    input logic [7:0] i_amount,
    input logic [1:0] i_type,
    input logic [4:0] i_rot,
    input logic i_register, i_carry,
    output logic [31:0] o_value,
    output logic o_carry, o_preserve, o_rrx
);
    wire [31:0] stage[0:5];
    assign stage[0]=i_value;
    for(genvar sa_rot_stage=0;sa_rot_stage<5;sa_rot_stage++)begin:g_rotate
        for(genvar sa_rot_bit=0;sa_rot_bit<32;sa_rot_bit++)begin:g_bit
            assign stage[sa_rot_stage+1][sa_rot_bit]=i_rot[sa_rot_stage]?stage[sa_rot_stage][(sa_rot_bit+(1<<sa_rot_stage))%32]:stage[sa_rot_stage][sa_rot_bit];
        end
    end
    wire [31:0] left_mask=32'hffffffff<<i_amount[4:0];
    wire [31:0] right_mask=32'hffffffff>>i_amount[4:0];
    // Precompute non-rotated result and pass-rotate mask in parallel with
    // stage[1..5] so stage[5] sees only a single 3-input 2:1 mux on o_value.
    (* keep *) logic [31:0] pass_rot, nonrot_val;
    always_comb begin
        for (int b = 0; b < 32; b++) begin
            if (i_amount == 8'd0) begin
                pass_rot[b]   = 1'b0;
                nonrot_val[b] = i_value[b];
                if (!i_register) case (i_type)
                    2'd1: nonrot_val[b] = 1'b0;
                    2'd2: nonrot_val[b] = i_value[31];
                    2'd3: nonrot_val[b] = (b == 31) ? i_carry : i_value[b + 1];
                    default: ;
                endcase
            end else if (i_type != 2'd3 && (|i_amount[7:5])) begin
                pass_rot[b]   = 1'b0;
                nonrot_val[b] = (i_type == 2'd2) ? i_value[31] : 1'b0;
            end else begin
                case (i_type)
                    2'd0: begin pass_rot[b] = left_mask[b];  nonrot_val[b] = 1'b0; end
                    2'd1: begin pass_rot[b] = right_mask[b]; nonrot_val[b] = 1'b0; end
                    2'd2: begin pass_rot[b] = right_mask[b]; nonrot_val[b] = i_value[31]; end
                    default: begin pass_rot[b] = 1'b1;       nonrot_val[b] = 1'b0; end
                endcase
            end
        end
        o_preserve=0;o_rrx=0;
        case(i_type)
            0:o_carry=stage[5][0];
            default:o_carry=stage[5][31];
        endcase
        if(i_amount==0)begin
            o_carry=i_carry;o_preserve=1;
            if(!i_register)case(i_type)
                1:begin o_carry=i_value[31];o_preserve=0;end
                2:begin o_carry=i_value[31];o_preserve=0;end
                3:begin o_carry=i_value[0];o_preserve=0;o_rrx=1;end
                default:;
            endcase
        end else if(i_type!=3&&|i_amount[7:5])begin
            o_carry=i_type==2 ? i_value[31] : i_amount==32 ?
                    (i_type==0 ? i_value[0] : i_value[31]) : 1'b0;
        end
    end
    assign o_value = (stage[5] & pass_rot) | (nonrot_val & ~pass_rot);
endmodule

module arm925t_rotate_xor (
    input logic [31:0] i_value,
    input logic [7:0] i_amount,
    input logic [1:0] i_type,
    input logic [4:0] i_rot,
    input logic i_register, i_carry, i_xor,
    output logic [31:0] o_value, o_value_xor,
    output logic o_carry, o_preserve, o_rrx
);
    wire [31:0] stage[0:5];
    assign stage[0]=i_value;
    for(genvar sa_rot_stage=0;sa_rot_stage<5;sa_rot_stage++)begin:g_rotate
        for(genvar sa_rot_bit=0;sa_rot_bit<32;sa_rot_bit++)begin:g_bit
            assign stage[sa_rot_stage+1][sa_rot_bit]=i_rot[sa_rot_stage]?stage[sa_rot_stage][(sa_rot_bit+(1<<sa_rot_stage))%32]:stage[sa_rot_stage][sa_rot_bit];
        end
    end
    wire [31:0] left_mask=32'hffffffff<<i_amount[4:0];
    wire [31:0] right_mask=32'hffffffff>>i_amount[4:0];
    (* keep *) logic [31:0] pass_rot, nonrot_val;
    always_comb begin
        for (int b = 0; b < 32; b++) begin
            if (i_amount == 8'd0) begin
                pass_rot[b]   = 1'b0;
                nonrot_val[b] = i_value[b];
                if (!i_register) case (i_type)
                    2'd1: nonrot_val[b] = 1'b0;
                    2'd2: nonrot_val[b] = i_value[31];
                    2'd3: nonrot_val[b] = (b == 31) ? i_carry : i_value[b + 1];
                    default: ;
                endcase
            end else if (i_type != 2'd3 && (|i_amount[7:5])) begin
                pass_rot[b]   = 1'b0;
                nonrot_val[b] = (i_type == 2'd2) ? i_value[31] : 1'b0;
            end else begin
                case (i_type)
                    2'd0: begin pass_rot[b] = left_mask[b];  nonrot_val[b] = 1'b0; end
                    2'd1: begin pass_rot[b] = right_mask[b]; nonrot_val[b] = 1'b0; end
                    2'd2: begin pass_rot[b] = right_mask[b]; nonrot_val[b] = i_value[31]; end
                    default: begin pass_rot[b] = 1'b1;       nonrot_val[b] = 1'b0; end
                endcase
            end
        end
        o_preserve=0;o_rrx=0;
        case(i_type)
            0:o_carry=stage[5][0];
            default:o_carry=stage[5][31];
        endcase
        if(i_amount==0)begin
            o_carry=i_carry;o_preserve=1;
            if(!i_register)case(i_type)
                1:begin o_carry=i_value[31];o_preserve=0;end
                2:begin o_carry=i_value[31];o_preserve=0;end
                3:begin o_carry=i_value[0];o_preserve=0;o_rrx=1;end
                default:;
            endcase
        end else if(i_type!=3&&|i_amount[7:5])begin
            o_carry=i_type==2 ? i_value[31] : i_amount==32 ?
                    (i_type==0 ? i_value[0] : i_value[31]) : 1'b0;
        end
    end
    (* keep *) wire [31:0] val_out     =  (stage[5] & pass_rot) | (nonrot_val & ~pass_rot);
    (* keep *) wire [31:0] val_xor_out = ((stage[5] & pass_rot) | (nonrot_val & ~pass_rot)) ^ {32{i_xor}};
    assign o_value     = val_out;
    assign o_value_xor = val_xor_out;
endmodule
