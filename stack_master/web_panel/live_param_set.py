#!/usr/bin/env python3
"""live_param_set.py <node> <json [[name, yaml_value], ...]>

Sets several parameters on a running node in ONE SetParameters call (the
`ros2 param set` CLI costs ~5 s per value on the Jetson). Prints one JSON line:
[{"name", "ok", "msg"}, ...]. Used by server.py's live sector-yaml apply.
"""
import json
import sys

import rclpy
import yaml
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter


def main():
    node_name, items = sys.argv[1].lstrip('/'), json.loads(sys.argv[2])
    rclpy.init()
    node = rclpy.create_node('web_panel_param_set')
    try:
        cli = node.create_client(SetParameters, '/%s/set_parameters' % node_name)
        if not cli.wait_for_service(timeout_sec=8.0):
            print(json.dumps([{'name': n, 'ok': False, 'msg': '/%s 노드를 찾을 수 없음' % node_name}
                              for n, _ in items]))
            return 1
        params = [Parameter(n, value=yaml.safe_load(v)).to_parameter_msg() for n, v in items]
        fut = cli.call_async(SetParameters.Request(parameters=params))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=8.0)
        if not fut.done() or fut.result() is None:
            print(json.dumps([{'name': n, 'ok': False, 'msg': '응답 없음 (timeout)'} for n, _ in items]))
            return 1
        out = [{'name': n, 'ok': r.successful, 'msg': r.reason or ''}
               for (n, _), r in zip(items, fut.result().results)]
        print(json.dumps(out, ensure_ascii=False))
        return 0 if all(o['ok'] for o in out) else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
