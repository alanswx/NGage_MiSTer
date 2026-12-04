// SPDX-License-Identifier: GPL-3.0-or-later
module predict_tb;
    logic i_clk=0, i_reset=1, i_clear=0, i_lookup=0, i_thumb=0, i_accept=0;
    logic [31:0] i_pc=0, i_update_pc=0, i_update_target=0, i_repair_link=0;
    logic i_update=0, i_update_thumb=0, i_update_taken=1, i_update_hit=0, i_repair=0;
    logic [1:0] i_update_state=0, i_update_kind=0, i_repair_action=0;
    logic [2:0] i_repair_pointer=0;
    logic [3:0] i_repair_count=0;
    // The predictor in the core's configuration (its defaults: 2,048
    // entries, so 32'h1100 shares an entry with 32'h100).
    wire o_hit,o_taken;
    wire [31:0] o_target;
    wire [1:0] o_state,o_kind;
    wire [2:0] o_pointer;
    wire [3:0] o_count;
    arm925t_predict dut (.*);
    int checks=0;
    // DIR_HISTORY: the bench's own copy of one set's state.
    logic [1:0] m_history, m_state;
    logic [3:0][1:0] m_counter;
    logic m_sure, m_taken;
    int sure_seen=0, unsure_seen=0, wrong=0;
    function automatic logic [1:0] moved(input logic [1:0] c, input logic taken);
        return taken ? (c==3?2'd3:c+2'd1) : (c==0?2'd0:c-2'd1);
    endfunction
    task automatic tick;
        #1; i_clk=1; #1; i_clk=0; #1;
    endtask
    task automatic check(input bit ok, input string label);
        checks++;
        assert(ok) else $fatal(1,"%s at check %0d",label,checks);
    endtask
    task automatic train(input logic [31:0] pc, target, input logic thumb=0,
                         input logic [1:0] kind=0);
        i_update=1; i_update_pc=pc; i_update_target=target;
        i_update_thumb=thumb; i_update_taken=1; i_update_hit=0; i_update_kind=kind;
        tick(); i_update=0;
    endtask
    task automatic lookup(input logic [31:0] pc, input logic thumb=0);
        i_pc=pc; i_thumb=thumb; i_lookup=1; tick(); i_lookup=0;
    endtask
    initial begin
        tick(); i_reset=0;
        lookup(32'h100); check(!o_hit && !o_taken,"reset miss");
        train(32'h100,32'h180);
        lookup(32'h100); check(o_hit && o_taken && o_target==32'h180 && o_state==3,"one-edge lookup; a new taken entry's history is taken, taken");
        lookup(32'h1100); check(!o_hit,"full source tag rejects index alias");
        lookup(32'h100,1); check(!o_hit,"source instruction state is tagged");
        // Same-edge write-first read must survive a disabled read clock.
        i_pc=32'h100; i_thumb=0; i_lookup=1;
        i_update=1; i_update_pc=32'h100; i_update_target=32'h1c0;
        tick(); i_lookup=0; i_update=0;
        check(o_taken && o_target==32'h1c0,"same-edge write-first");
        repeat(5) begin tick(); check(o_taken && o_target==32'h1c0,"collision output holds"); end
        train(32'h1100,32'h400);
        check(o_taken && o_target==32'h1c0,"held output unaffected by later alias write");
        lookup(32'h100); check(!o_hit,"replacement observed on next lookup");
        // DIR_HISTORY against the bench's copy of the set, from a new
        // entry there (taken). Updates name every history and
        // both outcomes; one in three comes with a repair and writes the
        // history, the others leave it; an accepted prediction shifts its
        // own direction in. The direction is the selected counter's when it
        // is saturated, the entry's own counter's otherwise.
        train(32'h100,32'h200);
        m_history=2'b11; m_state=2'b10; m_counter={4{2'b10}};
        for (int n=0;n<240;n++) begin
            lookup(32'h100);
            m_sure=m_counter[m_history]==0||m_counter[m_history]==3;
            m_taken=m_sure?m_counter[m_history][1]:m_state[1];
            check(o_hit&&o_taken==m_taken&&o_state==m_history,"direction and history against the bench's copy");
            sure_seen+=32'(m_sure); unsure_seen+=32'(!m_sure);
            if(n%4==1)begin   // the prediction is accepted
                i_accept=1; tick(); i_accept=0;
                m_history={m_history[0],m_taken};
            end
            i_update=1; i_update_pc=32'h100; i_update_target=32'h200; i_update_hit=1;
            i_update_state=2'(n/2); i_update_taken=1'((n/8+n/3)%2);
            i_repair=(n%3==0); i_repair_pointer=o_pointer; i_repair_count=o_count; i_repair_action=0;
            tick(); i_update=0; i_repair=0; tick();
            m_counter[i_update_state]=moved(m_counter[i_update_state],i_update_taken);
            m_state=moved(m_state,i_update_taken);
            if(n%3==0)m_history={i_update_state[0],i_update_taken};
        end
        check(sure_seen>20&&unsure_seen>20,"both sources of the direction were met");
        // A branch taken every other time, fetched again before its last
        // outcome is known (two predictions accepted before each update, as
        // in a short loop): wrong while its histories fill, then never. The
        // entry's own counter alone gets it wrong every time.
        train(32'h500,32'h600);
        begin
            logic [1:0] pending_history[$];
            logic pending_taken[$], pending_wrong[$];
            for(int n=0;n<60;n++) begin
                lookup(32'h500);
                pending_history.push_back(o_state); pending_taken.push_back(1'(n%2)); pending_wrong.push_back(o_taken!=1'(n%2));
                if(n>=30&&o_taken!=1'(n%2))wrong++;
                i_accept=1; tick(); i_accept=0;
                if(pending_history.size()==2||pending_wrong[0])begin
                    // the oldest outcome arrives; a wrong prediction comes with its repair and drops the younger fetches
                    i_update=1; i_update_pc=32'h500; i_update_target=32'h600; i_update_hit=1;
                    i_update_state=pending_history[0]; i_update_taken=pending_taken[0];
                    i_repair=pending_wrong[0]; i_repair_pointer=o_pointer; i_repair_count=o_count; i_repair_action=0;
                    tick(); i_update=0; i_repair=0; tick();
                    if(pending_wrong[0])begin
                        n-=pending_history.size()-1;   // the dropped fetches come again
                        pending_history.delete(); pending_taken.delete(); pending_wrong.delete();
                    end else begin
                        void'(pending_history.pop_front()); void'(pending_taken.pop_front()); void'(pending_wrong.pop_front());
                    end
                end
            end
        end
        check(wrong==0,"an alternating branch in a short loop is predicted once learned");
        i_update_hit=0; i_update_taken=1;
        // Exercise all indexes and high address bits independently of source code.
        for(int n=0;n<2048;n++) train(32'hfe000000+32'(n*2),32'h20000000+32'(n*4),1'(n%2));
        for(int n=0;n<2048;n++) begin
            lookup(32'hfe000000+32'(n*2),1'(n%2));
            check(o_taken && o_target==32'h20000000+32'(n*4),"all 2,048 entries");
        end
        // TABLE_2048: an entry is valid by the number of the last clear at
        // its writing; the sixteenth clear from there makes it count again.
        train(32'h7000,32'h7100);
        for(int n=0;n<15;n++) begin
            i_clear=1; tick(); i_clear=0;
            lookup(32'h7000); check(!o_hit,"an entry from before a clear is not valid");
        end
        i_clear=1; tick(); i_clear=0;
        lookup(32'h7000); check(o_hit && o_target==32'h7100,"the clears' number has come round");
        train(32'hfe000000,32'h20000000);
        i_clear=1; tick(); i_clear=0;
        check(!o_hit && o_count==0,"clear invalidates held entry and RAS");
        lookup(32'hfe000000);
        train(32'hfe000000,32'h9000);
        check(!o_hit,"held miss cannot become valid on later feedback");
        lookup(32'hfe000000);
        check(o_hit && o_target==32'h9000,"fresh lookup sees feedback after held miss");
        train(32'h400,32'h888,0,2);
        lookup(32'h400); check(o_taken && o_kind==2 && o_target==32'h888,"empty RAS uses checked BTB fallback");
        for(int n=0;n<10;n++) begin
            train(32'h100+32'(n*4),32'h800,0,1);
            lookup(32'h100+32'(n*4)); i_accept=1; tick(); i_accept=0;
            check(o_count==4'(n<8?n+1:8),"RAS bounded depth");
        end
        for(int n=9;n>=2;n--) begin
            lookup(32'h400);
            check(o_target==32'h104+32'(n*4),"RAS newest first after wrap");
            i_accept=1; tick(); i_accept=0;
        end
        check(o_count==0 && o_pointer==2,"RAS underflow guard");
        lookup(32'h400); i_accept=1; tick(); i_accept=0;
        check(o_count==0 && o_pointer==2,"empty return holds pointer");
        i_repair=1; i_repair_pointer=3; i_repair_count=2; i_repair_action=1; i_repair_link=32'h1235;
        // A cold direct redirect now launches its target on this repair edge.
        i_lookup=1;i_pc=32'h400;i_thumb=0;
        tick(); i_repair=0;i_lookup=0;
        check(o_taken&&o_target==32'h1235&&o_pointer==4&&o_count==3,
              "target lookup concurrent with call repair sees new RAS top");
        lookup(32'h400); check(o_target==32'h1235 && o_count==3 && o_pointer==4,"repair and actual call");
        i_repair=1; i_repair_pointer=4; i_repair_count=3; i_repair_action=2;
        tick(); i_repair=0; check(o_count==2 && o_pointer==3,"repair and actual return");
        train(32'h102,32'h801,1,1);
        lookup(32'h102,1); i_accept=1; tick(); i_accept=0;
        lookup(32'h400); check(o_target==32'h105,"Thumb link keeps state and halfword PC");
        i_clear=1; i_update=1; tick(); i_clear=0; i_update=0;
        lookup(32'h102,1); check(!o_hit && o_count==0,"clear wins simultaneous feedback");
        // BTB invalidation can accompany W recovery (CP15/MSR). The
        // checkpoint repair wins for the RAS, and its own action occurs once.
        i_clear=1;i_repair=1;i_repair_pointer=2;i_repair_count=2;
        i_repair_action=1;i_repair_link=32'h4567;i_accept=1;
        tick();i_clear=0;i_repair=0;i_accept=0;
        check(!o_hit&&o_pointer==3&&o_count==3,"clear plus call repair restores checkpoint once");
        train(32'h400,32'h888,0,2);lookup(32'h400);
        check(o_target==32'h4567,"call repair preserves its link across BTB invalidation");
        i_clear=1;i_repair=1;i_repair_pointer=3;i_repair_count=3;i_repair_action=2;i_accept=1;
        tick();i_clear=0;i_repair=0;i_accept=0;
        check(!o_hit&&o_pointer==2&&o_count==2,"clear plus return repair pops once");
        i_clear=1;i_repair=1;i_repair_pointer=5;i_repair_count=4;i_repair_action=0;
        tick();i_clear=0;i_repair=0;
        check(o_pointer==5&&o_count==4,"serial recovery preserves pre-instruction checkpoint");
        $display("PASS predictor: %0d checks",checks); $finish;
    end
endmodule
