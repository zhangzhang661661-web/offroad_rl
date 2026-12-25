"""独立处理同步步进请求，避免阻塞主进程的Gazebo状态回调。"""
import sys

sys.path.append("/usr/lib/python3/dist-packages")
from gz.transport13 import Node
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.world_control_pb2 import WorldControl


def main():
    node = Node()
    service = sys.argv[1]
    for line in sys.stdin:
        request = WorldControl(pause=True, multi_step=int(line))
        received, reply = node.request(service, request, WorldControl, Boolean, 5000)
        print("ok" if received and reply.data else "failed", flush=True)


if __name__ == "__main__":
    main()
