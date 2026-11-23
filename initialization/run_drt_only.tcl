read_lef $::env(DRT_TECH_LEF)
# ISPD18 testcases carry tech and cells in one LEF: DRT_CELL_LEF is empty.
if {[info exists ::env(DRT_CELL_LEF)] && $::env(DRT_CELL_LEF) ne ""} {
  read_lef $::env(DRT_CELL_LEF)
}
read_def $::env(DRT_INPUT_DEF)

# DRT_SIGNALIZE_PG=1 (ISPD18): regular nets tagged USE POWER/GROUND are routed
# as signals, otherwise detailed_route stops with DRT-0305 (ispd18_test2).
if {[info exists ::env(DRT_SIGNALIZE_PG)] && $::env(DRT_SIGNALIZE_PG) eq "1"} {
  foreach net [[ord::get_db_block] getNets] {
    if {![$net isSpecial] && [$net getSigType] in {POWER GROUND}} {
      $net setSigType SIGNAL
    }
  }
}

read_guides $::env(DRT_INPUT_GUIDE)

# Optional DRT_ROUTING_LAYERS, e.g. Metal1-Metal9 for ISPD18.
if {[info exists ::env(DRT_ROUTING_LAYERS)] && $::env(DRT_ROUTING_LAYERS) ne ""} {
  set_routing_layers -signal $::env(DRT_ROUTING_LAYERS)
}

set_thread_count [expr {int($::env(DRT_THREADS))}]

# Optional DRT_END_ITER stops detailed routing after that DR iteration.
set end_iter_args {}
if {[info exists ::env(DRT_END_ITER)] && $::env(DRT_END_ITER) ne ""} {
  set end_iter_args [list -droute_end_iter $::env(DRT_END_ITER)]
}

detailed_route \
  -output_drc $::env(DRT_DRC_REPORT) \
  -output_maze $::env(DRT_MAZE_LOG) \
  -verbose [expr {[info exists ::env(DRT_VERBOSE)] ? $::env(DRT_VERBOSE) : 0}] \
  {*}$end_iter_args

write_def $::env(DRT_OUTPUT_DEF)
