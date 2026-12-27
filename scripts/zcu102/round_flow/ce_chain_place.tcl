# Sourced right after place_design to optimize BUFGCE clock-enable chains:
#   enable logic -> *_clk_en_q (rising edge) -> *_clk_en_neg_q (falling edge) -> BUFGCE/CE
# Both registers of a weak chain are evaluated along the line between enable logic and BUFGCE, keeping the best slack.
# points on the line between the enable logic and the BUFGCE, and the best estimated slack is kept and locked.
# Nothing here is fatal: a chain that cannot be improved goes back to where place_design put it.
proc cp_pin_slack {pin} {
    set p [get_timing_paths -quiet -to $pin -max_paths 1 -setup]
    if {[llength $p] == 0} {return 9.0}
    return [get_property SLACK [lindex $p 0]]
}
proc cp_chain_slacks {src neg buf} {
    set a 9.0
    foreach pin [get_pins -quiet -of_objects $src -filter {DIRECTION == IN && REF_PIN_NAME != C}] {
        set s [cp_pin_slack $pin]; if {$s < $a} {set a $s}
    }
    set b [cp_pin_slack [get_pins -of_objects $neg -filter {REF_PIN_NAME == D}]]
    set c [cp_pin_slack [get_pins -of_objects $buf -filter {REF_PIN_NAME == CE}]]
    return [list [expr {min($a,$b,$c)}] $a $b $c]
}
proc cp_site_ok {s letters pat} {
    foreach hc [get_cells -quiet -of_objects [get_bels -quiet -of_objects $s -filter "NAME =~ $pat"]] {
        if {[string match RAM* [get_property REF_NAME $hc]] || [string match SRL* [get_property REF_NAME $hc]]} {return 0}
    }
    return 1
}
# Nearest legal flip-flop position to (tx,ty). Only a bit whose LUTs and flip-flops are all free is used.
proc cp_place_near {cell tx ty} {
    for {set r 0} {$r <= 30} {incr r} {
        for {set dx [expr {-$r}]} {$dx <= $r} {incr dx} {
            set rem [expr {$r - abs($dx)}]
            foreach dy [expr {$rem == 0 ? {0} : [list $rem [expr {-$rem}]]}] {
                set n "SLICE_X[expr {$tx+$dx}]Y[expr {$ty+$dy}]"
                set s [get_sites -quiet $n]
                if {[llength $s] != 1} {continue}
                foreach {pat letters} {"*/\[ABCD\]*" {C A B D} "*/\[EFGH\]*" {G E F H}} {
                    if {![cp_site_ok $s $letters $pat]} {continue}
                    foreach L $letters {
                        set busy 0
                        foreach e {6LUT 5LUT FF FF2} {
                            if {[llength [get_cells -quiet -of_objects [get_bels -quiet "$n/$L$e"]]] != 0} {set busy 1; break}
                        }
                        if {$busy} {continue}
                        if {![catch {place_cell $cell "$n/${L}FF"}]} {return "$n/${L}FF"}
                    }
                }
            }
        }
    }
    error "no free flip-flop near $tx,$ty"
}
proc cp_bel {cell} {return "[get_property LOC $cell]/[lindex [split [get_property BEL $cell] .] end]"}
proc cp_put {cell bel} {
    if {[cp_bel $cell] eq $bel} {return}
    unplace_cell $cell; place_cell $cell $bel
}
proc cp_xy {loc} {if {![regexp {^SLICE_X([0-9]+)Y([0-9]+)$} $loc -> x y]} {error "not a slice: $loc"}; return [list $x $y]}
# The slice closest to a BUFGCE, compared on the device-wide RPM grid.
proc cp_slice_near {site} {
    set gx [get_property RPM_X $site]; set gy [get_property RPM_Y $site]
    set all [get_sites -filter {NAME =~ SLICE_X*Y*0}]
    set best 1e12; set hit ""
    foreach n $all x [get_property RPM_X $all] y [get_property RPM_Y $all] {
        set d [expr {abs($x-$gx)+abs($y-$gy)}]
        if {$d < $best} {set best $d; set hit $n}
    }
    return [cp_xy [get_property NAME [get_sites $hit]]]
}
proc cp_fix_chain {neg goal} {
    set src [get_cells -of_objects [get_pins -leaf -of_objects [get_nets -of_objects [get_pins -of_objects $neg -filter {REF_PIN_NAME == D}]] -filter {DIRECTION == OUT}]]
    set buf [get_cells -of_objects [get_pins -leaf -of_objects [get_nets -of_objects [get_pins -of_objects $neg -filter {REF_PIN_NAME == Q}]] -filter {REF_PIN_NAME == CE && DIRECTION == IN}] -filter {REF_NAME == BUFGCE}]
    if {[llength $src] != 1 || [llength $buf] != 1} {error "unexpected chain at $neg"}
    set was [cp_chain_slacks $src $neg $buf]
    set tag [regsub {_clk_en_neg_q_reg.*$} [file tail [get_property NAME $neg]] ""]
    puts [format "CE_CHAIN %-12s before min=%.3f logic=%.3f half=%.3f ce=%.3f" $tag {*}$was]
    if {[lindex $was 0] >= $goal} {return}
    set src0 [cp_bel $src]; set neg0 [cp_bel $neg]
    set best $was; set srcb $src0; set negb $neg0
    set rc [catch {
        foreach c [list $src $neg] {
            foreach pb [get_pblocks -quiet -of_objects $c] {catch {remove_cells_from_pblock $pb $c}}
            catch {set_property IS_BEL_FIXED 0 $c}; catch {set_property IS_LOC_FIXED 0 $c}
        }
        # Pull from the enable register, which sits next to its logic, towards the BUFGCE.
        lassign [cp_xy [get_property LOC $src]] x0 y0
        lassign [cp_slice_near [get_sites -of_objects $buf]] x1 y1
        foreach fs {0.0 0.15 0.3 0.45} {
            foreach fn {0.4 0.55 0.7 0.85} {
                if {$fn <= $fs + 0.1 || [lindex $best 0] >= $goal} {continue}
                if {[catch {
                    if {$fs == 0.0} {cp_put $src $src0} else {
                        unplace_cell $src
                        cp_place_near $src [expr {round($x0+$fs*($x1-$x0))}] [expr {round($y0+$fs*($y1-$y0))}]
                    }
                    unplace_cell $neg
                    cp_place_near $neg [expr {round($x0+$fn*($x1-$x0))}] [expr {round($y0+$fn*($y1-$y0))}]
                    set now [cp_chain_slacks $src $neg $buf]
                } why]} {puts "CE_CHAIN $tag try $fs/$fn skipped: $why"; continue}
                if {[lindex $now 0] > [lindex $best 0]} {set best $now; set srcb [cp_bel $src]; set negb [cp_bel $neg]}
            }
        }
    } err]
    if {$rc} {puts "CE_CHAIN $tag search stopped: $err"}
    # Free both positions first, so that one cannot block the other.
    catch {unplace_cell $src}; catch {unplace_cell $neg}
    place_cell $src $srcb; place_cell $neg $negb
    if {$srcb ne $src0 || $negb ne $neg0} {
        foreach c [list $src $neg] {set_property IS_LOC_FIXED 1 $c; set_property IS_BEL_FIXED 1 $c}
    }
    puts [format "CE_CHAIN %-12s after  min=%.3f logic=%.3f half=%.3f ce=%.3f  %s %s" $tag {*}$best $srcb $negb]
}
proc cp_fix_all {goal} {
    foreach neg [get_cells -hier -filter {IS_SEQUENTIAL == 1 && NAME =~ "zcu102_system_i/core/*_clk_en_neg_q_reg*"}] {cp_fix_chain $neg $goal}
}
