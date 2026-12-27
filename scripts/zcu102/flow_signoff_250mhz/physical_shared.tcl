# Shared-Conv candidate: natural placement, with read-only native structure
# checks before placement and after the last routed physical optimization.
# This hook adds no timing exceptions, pblocks, or primitive placement locks.
proc zcu102_audit_decoder_replicas {output phase expected_mode private_lanes frozen_root} {
 if {$phase ni {preplace post_route} || $expected_mode ne "required" || $private_lanes != 2} {
  error "Shared-Conv audit requires the explicit two-lane resident architecture"
 }
 set full {zcu102_system_i/core/inst/u_top/u_pipeline/u_fullchain}
 set private "${full}/u_transformer_core/u_weighted_layer/g_private_linear.u_endpoint/g_quad.parallel_endpoint/"
 set shared "${full}/g_shared_compute.u_shared_compute_fabric/u_shared_staged_buffer/g_bitplane_stage.u_decoder/g_ring.decoder/"
 # Decoupled 1,442-DSP architecture: 2x252 hybrid Transformer DSPs + 4x186 Conv DSPs (+ 86 Stem + 96 FOUR12 attn + 12 aux)
 set hybrid 1
 set assist 1
 set lane_dsps 252
 set bram36 0
 set bram18 0
 set decoder_private "${private}decoder/"
 set shared_operator "${full}/g_shared_compute.u_shared_compute_fabric/u_shared_operator/g_local_pe_cluster"
 set cache "${full}/u_transformer_core/u_weighted_layer/g_external_weight_streamer.u_weight_streamer/u_refill_frontend/u_reader/g_cached.u_reader/"
 set decoders [dict create]; set dsp_shared [dict create]; set dsp_private [dict create]
 set row_lutram [dict create]; set cache_bram 0.0
 set f [open [file join $output shared_native_scope_${phase}.tsv] w]
 puts $f "kind\tgroup\tprimitive\tref\tlocation"
 foreach c [get_cells -quiet -hier -filter {IS_PRIMITIVE == 1}] {
  set n [get_property NAME $c];set ref [get_property REF_NAME $c];set loc [get_property LOC $c]
  if {[string first "${full}/u_conv_core/u_p24_core/g_internal_operator." $n]==0 ||
      [string first "${full}/u_conv_core/u_p24_core/g_internal_weight_buffer." $n]==0} {
   error "Dedicated Conv hardware remains in shared architecture: $n"
  }
  if {[string first $cache $n]==0} {
   if {$ref eq "RAMB36E2"} {set cache_bram [expr {$cache_bram+1.0}]}
   if {$ref eq "RAMB18E2"} {set cache_bram [expr {$cache_bram+0.5}]}
  }
  if {[string first $private $n]==0} {
   set rel [string range $n [string length $private] end]
   if {[regexp {^spatial_lane\[0\]\.weight_owner\.local_weight_bank\[([0-9]+)\][./]} $rel -> pe] && [string match RAM* $ref]} {
    if {$pe<0 || $pe>23} {error "Private weight PE outside 0..23"}
    if {$ref eq "RAMB36E2" || $ref eq "RAMB18E2"} {
     # The 64x320 resident row is stored as a BRAM stripe when SPK_TF_BRAM_ROWS is set.
     if {![info exists ::env(SPK_TF_BRAM_ROWS)]} {error "Private payload must use distributed LUTRAM, not block RAM: $n/$ref"}
     if {$ref eq "RAMB36E2"} {incr bram36} else {incr bram18}
     dict incr row_lutram $pe; puts $f "weight_bram\t$pe\t$n\t$ref\t$loc"; continue
    }
    if {[get_property PRIMITIVE_LEVEL $c] eq "MACRO" && [regexp {^RAM(16|32|64|128|256)} $ref]} {continue}
    if {[string match RAMD* $ref] || [string match RAMS* $ref]} {dict incr row_lutram $pe} else {error "Unexpected private RAM primitive: $n/$ref"}
    if {$phase eq "post_route" && $loc eq {}} {error "Unplaced private LUTRAM: $n"}
    puts $f "weight_lutram\t$pe\t$n\t$ref\t$loc"
   }
   if {$ref eq "DSP48E2"} {
    if {![regexp {^spatial_lane\[([01])\]\.arithmetic/} $rel -> lane]} {error "Unexpected private DSP: $n"}
    dict incr dsp_private $lane
    if {$phase eq "post_route" && $loc eq {}} {error "Unplaced private DSP: $n"}
    puts $f "private_dsp\t$lane\t$n\t$ref\t$loc"
   }
  }
  # Vivado can lift the hybrid MAC arrays above the logical private endpoint.
  if {$hybrid && $ref eq "DSP48E2" && [regexp {^zcu102_system_i/core/spatial_lane\[([01])\]\.arithmetic/arithmetic/pair\[[0-9]+\]\.group8\[[0-3]\]\.lane\[(?:[4-7]\]\.hard|[23]\]\.assist)\.dsp/u_dsp48e1$} $n -> lane]} {
   dict incr dsp_private $lane
   if {$phase eq "post_route" && $loc eq {}} {error "Unplaced hybrid DSP: $n"}
   puts $f "private_dsp\t$lane\t$n\t$ref\t$loc"
  }
  if {$ref eq "DSP48E2" && [string first $shared_operator $n]==0} {
   set rel [string range $n [string length $shared_operator] end]
   if {![regexp {^\[([0-3])\]\.u_pe_cluster/} $rel -> group]} {error "Unmapped shared DSP: $n"}
   dict incr dsp_shared $group
   if {$phase eq "post_route" && $loc eq {}} {error "Unplaced shared DSP: $n"}
   puts $f "shared_dsp\t$group\t$n\t$ref\t$loc"
  }
  if {![string match FD* $ref] || ![regexp {g_local_outputs[./]g_record_replica\[([0-9]+)\][./]record_q_reg\[([0-9]+)\]} $n -> copy bit]} {continue}
  set domain {}
  if {[string first $decoder_private $n]==0} {set domain private}
  if {[string first $shared $n]==0} {set domain shared}
  if {$domain eq {} || $copy<0 || $copy>3 || $bit<0 || $bit>319} {error "Unexpected decoder replica: $n"}
  set key "$domain/$copy/$bit"
  if {[dict exists $decoders $key]} {error "Duplicate decoder bit $key"}
  dict set decoders $key $n
  set dp [get_pins -quiet -of_objects $c -filter {REF_PIN_NAME == D}]
  set qp [get_pins -quiet -of_objects $c -filter {REF_PIN_NAME == Q}]
  if {[llength $dp]!=1 || [llength $qp]!=1} {error "Decoder D/Q missing: $n"}
  set dn [get_nets -quiet -of_objects $dp];set qn [get_nets -quiet -of_objects $qp]
  if {[llength $dn]!=1 || [llength $qn]!=1 || [llength [get_pins -quiet -leaf -of_objects $qn -filter {DIRECTION == IN}]]==0} {error "Disconnected decoder replica: $n"}
  if {$phase eq "post_route" && $loc eq {}} {error "Unplaced decoder replica: $n"}
  puts $f "decoder\t$key\t$n\t$ref\t$loc"
 }
 close $f
 if {[dict size $decoders]!=2560} {error "Expected eight 320-bit shared/private decoder copies"}
 foreach domain {shared private} {foreach copy {0 1 2 3} {for {set bit 0} {$bit<320} {incr bit} {
  if {![dict exists $decoders "$domain/$copy/$bit"]} {error "Missing decoder bit $domain/$copy/$bit"}
 }}}
 set groups {0 1 2 3}
 if {[dict size $dsp_shared]!=[llength $groups] || [dict size $dsp_private]!=2 || [dict size $row_lutram]!=24} {error "Incomplete native arithmetic/weight inventory: Conv=$dsp_shared TF=$dsp_private weights=[dict size $row_lutram]"}
 set shared_dsp_total 0; foreach group $groups {
  set gc [dict get $dsp_shared $group]
  set expect 186
  if {$gc!=$expect} {error "Conv DSP mismatched cluster $group, expected $expect got $gc"}
  incr shared_dsp_total $gc
 }
 foreach lane {0 1} {if {[dict get $dsp_private $lane]!=$lane_dsps} {error "Expected $lane_dsps DSP per private spatial lane"}}
 for {set pe 0} {$pe<24} {incr pe} {if {[dict get $row_lutram $pe]<1} {error "Private weight LUTRAM missing: $pe"}}
 set h [open [file join $frozen_root rtl v8_bitplane_axi_reader.sv] r];set code [read $h];close $h
 if {![regexp {parameter integer ZCU102_CACHE_BANKS\s*=\s*([0-9]+)} $code -> banks] || $banks<1 || $banks>96} {error "Missing explicit frozen cache geometry"}
 if {$cache_bram!=4*$banks} {error "Resident encoded cache missing or changed: $cache_bram expected=[expr {4*$banks}]"}
 set h [open [file join $output shared_native_counts_${phase}.txt] w]
 puts $h "shared_dsp=$shared_dsp_total\nprivate_dsp=[expr {2*$lane_dsps}]\nprivate_ramb36=$bram36\nprivate_ramb18=$bram18\ndecoder_ffs=2560\ndedicated_conv_primitives=0\nencoded_cache_bram=$cache_bram"
 close $h
 if {$phase eq "post_route"} {
  report_exceptions -file [file join $output route_exceptions.rpt]
  write_xdc -force [file join $output route_constraints.xdc]
 }
 puts "SHARED_CONV_NATIVE_SCOPE_PASS_NOT_TIMING phase=$phase shared_dsp=$shared_dsp_total private_dsp=[expr {2*$lane_dsps}] decoder_ffs=2560 cache_bram=$cache_bram"
}

if {[info exists ::zcu102_decoder_audit_define_only]} {
 if {$::zcu102_decoder_audit_define_only ne "1"} {error "Invalid definition-only audit mode"}
 return
}
if {![info exists source_root] || ![info exists private_lanes]} {error "Missing frozen source or lane count"}
zcu102_audit_decoder_replicas $output preplace required $private_lanes $source_root
puts "SHARED_CONV_NATURAL_PLACEMENT_NO_TIMING_EXCEPTIONS"
