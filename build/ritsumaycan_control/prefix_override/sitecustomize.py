import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/ubuntu/claude_workspace/bkc-gakusai-2026/ritsu-may-can/install/ritsumaycan_control'
