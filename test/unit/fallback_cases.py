# SPDX-License-Identifier: Apache-2.0
"""Programs for fallback mode, shared by test_contracts.py and rtl_cycles.py."""

# name: (rule, source); chip 1a05849 runs each of these differently than specified
BAD_ON_FALLBACK = {
    "R1_skip_to_end": ("R1", "movi r1,0\nloop_imm 5, e\ncmpi r1, 0\njz e\nnop\ne: addi r0, 1\nhalt"),
    "R1_infinite": ("R1", "loop_inf e\ncmpi r1, 0\njz e\nnop\ne: addi r0, 1"),
    "R1_return_to_end": ("R1", "loop_imm 5, e\nnop\ncall f\ne: nop\nhalt\nf: ret"),
    "R2_before_end": ("R2", "loop_imm 5, e\nmovi r1,2\na: addi r0,1\ndjnz r1, a\ne: addi r0, 16\nhalt"),
    "R2_at_end": ("R2", "loop_imm 5, e\nmovi r1,2\na: addi r0,1\ne: djnz r1, a\nhalt"),
    "R2_out_and_back": ("R2", "loop_imm 5, e\ns: addi r0, 1\nbit_test r0, 0\njnz out\ne: nop\nhalt\nout: jmp s"),
    "R2_loop_at_end": ("R2", "loop_imm 5, e\nnop\nnop\ne: loop_imm 2, f\nnop\nf: nop\nhalt"),
    "R2_cancel_before_end": ("R2", "loop_imm 5, e\nnop\nloop_cancel\ne: nop\nhalt"),
    "R3": ("R3", "loop_8 e [3]\ne: addi r0, 1\nhalt"),
    "STALE_INF_2": ("STALE_INF", "loop_inf a\njmp x\na: nop\nx: loop_cancel\nloop_imm 3, e\nnop\ne: addi r0, 1\nhalt"),
    "STALE_INF_1": ("STALE_INF", "loop_inf a\njmp x\na: nop\nx: loop_cancel\nloop_imm 4, e\ne: addi r0, 1\nhalt"),
    "R3_infinite": ("R3", "loop_inf e [1]\ne: addi r0, 1\nhalt"),
}

# name: source; these run as specified on every core
GOOD_ON_FALLBACK = {
    "plain_loop": "loop_imm 5, e\nnop\ne: addi r0, 1\nhalt",
    "one_instruction": "loop_8 e\ne: addi r0, 1\nhalt",
    "delay_two_instructions": "loop_8 e [3]\naddi r0, 1\ne: addi r0, 1\nhalt",
    "delay_count_1": "loop_imm 1, e [3]\ne: addi r0, 1\nhalt",
    "branch_two_before_end": "loop_imm 5, e\nmovi r1,2\na: addi r0,1\ndjnz r1, a\nnop\ne: addi r0, 16\nhalt",
    "branch_to_before_end": "loop_imm 5, e\njz x\nnop\nx: nop\ne: addi r0, 1\nhalt",
    "leave_infinite_loop": "loop_inf e\nwait_any_tmo 0\njtmo out\ne: nop\nout: loop_cancel\nhalt",
    "long_loop_after_infinite": "loop_inf a\njmp x\na: nop\nx: loop_cancel\nloop_imm 3, e\nnop\nnop\ne: addi r0, 1\nhalt",
    "delayed_loop_after_infinite": "loop_inf a\njmp x\na: nop\nx: loop_cancel\nloop_imm 3, e [1]\nnop\ne: addi r0, 1\nhalt",
    "cleared_in_between": "loop_inf a\njmp x\na: nop\nx: loop_imm 1, b [1]\nnop\nb: nop\nloop_8 e\ne: addi r0, 1\nhalt",
    "leave_for_good": "loop_imm 5, e\nnop\njz out\ne: nop\nout: halt",
    "leave_and_rearm": "x: loop_imm 5, e\nnop\njz x\ne: nop\nhalt",
    "branch_to_end_when_not_armed": "jz e\nnop\ne: nop\nhalt",
}
