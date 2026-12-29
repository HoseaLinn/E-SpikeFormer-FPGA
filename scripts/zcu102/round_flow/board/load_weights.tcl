# xsct load_weights.tcl <weight_set_dir>
# 换权重：把一套权重装入 DDR 和加速器寄存器，不重新综合，也不重新下载比特流。
# 时机：program_and_stage.tcl 之后、第一次推理之前；以后每次换权重时，等加速器空闲再运行一次。
# weight_set_dir 由 pack_weights.py 生成。重新下载比特流或复位 PL 后必须重新运行。
set d [file normalize [lindex $argv 0]]
set CORE 0xA0000000
proc hex {a} {return [format 0x%08x [expr {$a}]]}
proc rd {a} {set v [lindex [split [string trim [mrd -force [hex $a]]]] end]; return [expr "0x[string map {0x {}} $v]"]}
proc u32 {p o} {set h [open $p rb]; seek $h $o; binary scan [read $h 4] iu v; close $h; return $v}
connect; configparams force-mem-accesses 1
targets -set -nocase -filter {name =~ "PSU*"}
if {[rd [expr {$CORE+0x260}]] != 0x57545231} {disconnect; error "This bitstream has no run-time weight interface"}
if {[lindex $argv 1] eq "--clear-completed"} {
    if {[rd 0xA000000C] != 0x26122811} {disconnect; error "Unexpected build"}
    set s [rd 0xA0000004]
    set cs [rd 0xA00000F0]
    puts [format "BEFORE_SWAP status=0x%08x campaign=0x%08x" $s $cs]
    # Only acknowledge a finished and quiescent campaign with no fault,
    # outstanding reads or queued results. CLEAR=2 is not a PL reset.
    if {($s & 0x10002f) == 0x100004 && ($cs & 0xffc) == 0x088} {
        mwr -force 0xA0000000 2
        after 10
        puts [format "CLEARED_DONE status=0x%08x" [rd 0xA0000004]]
    }
}
if {([rd [expr {$CORE+0x4}]] & 1) == 0} {disconnect; error "Accelerator is busy: wait for the running images first"}
targets -set -nocase -filter {name =~ "*A53*0*"}
catch {stop}
set files {{stem_weight.bin 0x1F040000} {stem_bias.bin 0x1F041000} {conv_bias.bin 0x201FC000} {bpc.bin 0x24000000} {tf_stream.bin 0x25000000}}
foreach f $files {lassign $f n a; dow -data "$d/$n" $a}
targets -set -nocase -filter {name =~ "PSU*"}
foreach f $files {
    lassign $f n a; set sz [file size "$d/$n"]
    foreach o [list 0 [expr {$sz/8*4}] [expr {$sz-4}]] {
        if {[rd [expr {$a+$o}]] != [u32 "$d/$n" $o]} {disconnect; error "DDR check failed: $n offset $o"}
    }
}
set before [rd [expr {$CORE+0x27C}]]
set fh [open "$d/conv_table.bin" rb]; set n 0
while {[string length [set rec [read $fh 20]]] == 20} {
    binary scan $rec iuiuiuiuiu slot d0 d1 d2 d3
    foreach {o v} [list 0x268 $d0 0x26C $d1 0x270 $d2 0x274 $d3 0x278 $slot] {mwr -force [hex [expr {$CORE+$o}]] [hex $v]}
    incr n
}
close $fh
set words [expr {[file size "$d/tf_stream.bin"]/16}]
mwr -force [hex [expr {$CORE+0x264}]] [hex $words]
set stored [expr {([rd [expr {$CORE+0x27C}]] - $before) & 0xFFFF}]
set actual_words [rd [expr {$CORE+0x264}]]
if {$n != 128 || $stored != $n || $actual_words != $words} {disconnect; error "Register load failed: records=$n stored=$stored words=$actual_words"}
puts "RUNTIME_WEIGHTS_READY set=$d records=$stored tf_words=$words"
disconnect
