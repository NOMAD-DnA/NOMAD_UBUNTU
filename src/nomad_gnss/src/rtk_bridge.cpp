// SSH stdin/stdout JSON-lines bridge to the running GNSS node's RTK control socket.
// Replaces `python3 -m nomad_gnss.rtk_control`. Takes no arguments: settings and
// credentials arrive only on stdin and are never written to argv, logs or disk.
#include "nomad_gnss/rtk.hpp"

int main() { return nomad_gnss::rtk_bridge_main(); }
