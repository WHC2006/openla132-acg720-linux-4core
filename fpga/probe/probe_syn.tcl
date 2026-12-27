set_device -name GW5AT-138 -device_version B GW5AT-LV138PG484AC1/I0

add_file -type verilog probe/cache_probe_top.v
add_file -type verilog src/openla132_all.v


set_option -top_module cache_probe_top
set_option -include_path src
set_option -include_path src/openla132/include
set_option -verilog_std v2001
run syn
