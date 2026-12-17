#!/bin/sh
# Host-side test of the ble_json protocol state machine. No NimBLE, WLED or hardware needed.
#   ./run_tests.sh        -> builds against the v2 logic (must FAIL: reproduces the board bug) and the current logic (must PASS)
set -e
cd "$(dirname "$0")"
CXX=${CXX:-g++}   # e.g. CXX="python3 -m ziglang c++" when no host g++ is installed
$CXX -std=c++17 -O1 -Wall -I v2 test_core.cpp -o /tmp/test_core_v2
$CXX -std=c++17 -O1 -Wall -I .. test_core.cpp -o /tmp/test_core_fixed
echo "######## v2 logic (expected: FAILED) ########"
if /tmp/test_core_v2 > /tmp/test_core_v2.out; then echo "v2 unexpectedly passed"; cat /tmp/test_core_v2.out; exit 1; fi
cat /tmp/test_core_v2.out
echo
echo "######## current logic (expected: PASSED) ########"
/tmp/test_core_fixed
echo
echo "######## advertising / boot policy (current logic, expected: PASSED) ########"
$CXX -std=c++17 -O1 -Wall -I .. test_adv.cpp -o /tmp/test_adv
/tmp/test_adv
echo
echo "######## BLE name validation (v6, expected: PASSED) ########"
$CXX -std=c++17 -O1 -Wall -I .. test_name.cpp -o /tmp/test_name
/tmp/test_name
echo
echo "######## app transport (protocol v2, expected: PASSED) ########"
$CXX -std=c++17 -O1 -Wall -I .. test_app.cpp -o /tmp/test_app
/tmp/test_app
echo
echo "######## Wi-Fi idle policy (expected: PASSED) ########"
$CXX -std=c++17 -O1 -Wall -I ../../../wled00 test_wifi.cpp -o /tmp/test_wifi
/tmp/test_wifi
echo
echo "######## streamed pages (expected: PASSED) ########"
$CXX -std=c++17 -O1 -Wall -I .. test_stream.cpp -o /tmp/test_stream
/tmp/test_stream
echo
echo "harness OK: bug reproduced on v2 logic, fixed on current logic, adv/boot, name, app transport, Wi-Fi idle and streaming passed"
