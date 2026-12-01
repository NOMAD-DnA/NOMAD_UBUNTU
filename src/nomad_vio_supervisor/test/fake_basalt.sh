#!/bin/bash
# Test stand-in for run_basalt_cpp.sh: records its start, then idles.
echo "$$" >> "$NOMAD_TEST_STARTS"
sleep 1000 &
wait
