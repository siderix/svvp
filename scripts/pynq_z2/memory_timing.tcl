# SPDX-License-Identifier: CERN-OHL-S-2.0
# Copyright (c) 2026 SVVP Contributors
proc siderix_pin_paths {out cell site ref p kind group mode} {
    foreach delay {max min} {
        set row [list $cell $site $ref $p $kind $delay]
        set status unmapped
        set fields [lrepeat 10 ""]
        if {[llength $group]} {
            set how [expr {$kind in {DOUT FF_Q RESP_Q} ? "-through" : "-to"}]
            if {[catch {get_timing_paths -quiet -delay_type $delay -max_paths 1 $how $group} path]} {
                set status query_error
            } elseif {![llength $path]} {
                set nets [get_nets -quiet -of_objects $group -filter {TYPE == SIGNAL}]
                set status [expr {[llength $nets] ? "no_path" : "constant_or_unused"}]
            } else {
                set fields {}
                foreach field {SLACK DATAPATH_DELAY DATAPATH_LOGIC_DELAY DATAPATH_NET_DELAY LOGIC_LEVELS ENDPOINT_CLOCK STARTPOINT_PIN ENDPOINT_PIN} {
                    lappend fields [get_property $field $path]
                }
                set status [expr {[lindex $fields 0] eq "" ? "no_slack" : "timed"}]
                foreach field {STARTPOINT_PIN ENDPOINT_PIN} {
                    set c [get_cells -quiet -of_objects [get_pins -quiet [get_property $field $path]]]
                    lappend fields [get_tiles -quiet -of_objects [get_sites -quiet -of_objects $c]]
                }
            }
        }
        puts $out [join [concat $row [list $status] $fields $mode] "\t"]
    }
}

# Source from an open placed/routed design. Query each physical port, including
# tiled and replicated primitives. The clock pin alone does not identify DOUT.
proc siderix_memory_paths {file} {
    set out [open $file w]
    puts $out [join {cell site ref port pin check coverage slack_ns total_ns logic_ns route_ns levels clock start end start_tile end_tile ireg oreg cascade} "\t"]
    foreach cell [get_cells -quiet -hierarchical -filter {REF_NAME =~ URAM* || REF_NAME =~ RAMB*}] {
        set ref [get_property REF_NAME $cell]
        set pins [get_pins -quiet -of_objects $cell]
        foreach p {A B} {
            if {[string match URAM* $ref]} {
                set groups [list EN EN_$p RDB_WR RDB_WR_$p ADDR ADDR_$p DIN DIN_$p BWE BWE_$p DOUT DOUT_$p]
                set props [list IREG_PRE_$p OREG_$p CASCADE_ORDER_$p]
            } elseif {[string match *E1 $ref]} {
                # 7-series RAMB36E1/RAMB18E1 use DIADI/DOADO/DIPADIP/DOPADOP naming.
                set groups [list EN EN${p}* ADDR ADDR${p}* DIN DI*${p}* BWE WE${p}* DOUT DO*${p}*]
                set props [list {} DO${p}_REG CASCADE_ORDER_$p]
            } else {
                set groups [list EN EN${p}* ADDR ADDR${p}* DIN DIN*${p}* BWE WE${p}* DOUT DOUT*${p}*]
                set props [list {} DO${p}_REG CASCADE_ORDER_$p]
            }
            set mode {}
            foreach key $props {
                set value ""
                if {$key ne ""} { set value [get_property -quiet $key $cell] }
                lappend mode $value
            }
            foreach {kind pattern} $groups {
                set group [filter -quiet $pins "REF_PIN_NAME =~ ${pattern}*"]
                siderix_pin_paths $out $cell [get_property LOC $cell] $ref $p $kind $group $mode
            }
        }
    }
    # Group the accepted tuple's data inputs and launched Q paths separately.
    set commands {}
    foreach ff [get_cells -quiet -hierarchical -filter {REF_NAME =~ FD* && NAME =~ *bank_*_p*_q_reg*}] {
        if {[regexp {^(.*bank_[0-9]+)_p([0-9]+)_(en|we|addr|wdata|be)_q_reg} $ff _ bank p]} {
            dict lappend commands [list $bank $p] $ff
        }
    }
    dict for {key regs} $commands {
        lassign $key bank p
        foreach pin {D Q} {
            set group [get_pins -quiet -of_objects $regs -filter "REF_PIN_NAME == $pin"]
            siderix_pin_paths $out $bank "" FD $p FF_$pin $group [lrepeat 3 ""]
        }
    }
    # Collect fabric response pipeline FFs on pipelined multi-tile BRAM/SDP banks.
    set responses {}
    foreach ff [get_cells -quiet -hierarchical -filter {REF_NAME =~ FD* && (NAME =~ *p*_do_pipe_reg* || NAME =~ *r_pipe_reg*)}] {
        if {[regexp {^(.*bank_[0-9]+)/.*p([0-9]+)_do_pipe_reg} $ff _ bank p]} {
            dict lappend responses [list $bank $p] $ff
        } elseif {[regexp {^(.*bank_[0-9]+)/.*r_pipe_reg} $ff _ bank]} {
            dict lappend responses [list $bank 0] $ff
        }
    }
    dict for {key regs} $responses {
        lassign $key bank p
        set group [get_pins -quiet -of_objects $regs -filter {REF_PIN_NAME == Q}]
        siderix_pin_paths $out $bank "" FD $p RESP_Q $group [lrepeat 3 ""]
    }
    close $out
}
