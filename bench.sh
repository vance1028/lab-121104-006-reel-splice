#!/bin/sh
set -eu
mkdir -p build
case ${1:-} in
    simulate)
        case ${2:-} in routine|boundary|tail-reset|positive|long-first|early|low-retained) ;; *) exit 2 ;; esac
        iverilog -g2005 -Wall -s bench -o build/source.vvp fixture/source.v fixture/bench.v
        vvp build/source.vvp "+vectors=samples/$2.txt" "+wave=build/$2.vcd"
        test -s "build/$2.vcd"
        ;;
    synthesize-source)
        yosys -Q -q -p 'read_verilog fixture/source.v; hierarchy -check -top bench_source; proc; select -assert-none t:$dlatch t:$adlatch; synth -top bench_source; check -assert; write_json build/source.json'
        test -s build/source.json
        echo '传感台架数字部件综合完成，无锁存器'
        ;;
    *) echo '用法：sh bench.sh simulate routine|boundary，或 sh bench.sh synthesize-source' >&2; exit 2 ;;
esac
