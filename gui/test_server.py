"""Offline tests; never launch ROS or send vehicle commands."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import threading
import urllib.request
import urllib.error
import json

spec=importlib.util.spec_from_file_location("jsnd_gui",Path(__file__).with_name("server.py"))
g=importlib.util.module_from_spec(spec)
spec.loader.exec_module(g)

class TestConsole(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        root=Path(self.tmp.name)
        self.patches=patch.multiple(g,ROOT=root,RUN=root/".run",
            MAP_SRC=root/"stack_master/maps",MAP_INST=root/"install/maps",
            MPC_SRC=root/"stack_master/config/mpc.yaml",
            MPC_INST=root/"install/config/mpc.yaml",JOBS={})
        self.patches.start()
        g.RUN.mkdir()
        g.MPC_SRC.parent.mkdir(parents=True)
        g.MPC_INST.parent.mkdir(parents=True)
        yaml="controller_manager:\n  ros__parameters:\n    # retained\n    mpc_q_position: 20.0\n    mpc_horizon: 10\n    mpc_max_speed_mps: 7.0\n"
        g.MPC_SRC.write_text(yaml)
        g.MPC_INST.write_text(yaml)
        (root/"install/setup.bash").touch()
        (root/"gui").mkdir()
        (root/"gui/index.html").write_text("__SESSION_TOKEN__")

    def tearDown(self):
        self.patches.stop()
        self.tmp.cleanup()

    def test_map_validation(self):
        for invalid in ["..","../x","/absolute","a;ls",".","a b",""]:
            with self.assertRaises(ValueError):g.map_name(invalid)
        self.assertEqual(g.map_name("test0"),"test0")

    def test_config_save_and_stale_revision(self):
        rev=g.config()["revision"]
        g.update_config({"revision":rev,"values":{"mpc_q_position":21,"mpc_horizon":12}})
        self.assertIn("mpc_q_position: 21.0",g.MPC_SRC.read_text())
        self.assertIn("# retained",g.MPC_SRC.read_text())
        self.assertEqual(g.MPC_SRC.read_bytes(),g.MPC_INST.read_bytes())
        with self.assertRaises(ValueError):g.update_config({"revision":rev,"values":{"mpc_q_position":22}})
        with self.assertRaises(ValueError):g.update_config({"revision":g.config()["revision"],"values":{"mpc_max_speed_mps":9}})

    def test_map_sync_no_overwrite(self):
        a=g.MAP_INST/"t";a.mkdir(parents=True)
        (a/"t.png").write_bytes(b"image")
        (a/"t.yaml").write_text("map")
        g.sync_map("t")
        self.assertTrue(g.map_info("t")["source_map"])
        (a/"t.png").write_bytes(b"changed")
        with self.assertRaises(ValueError):g.sync_map("t")
        self.assertEqual((g.MAP_SRC/"t/t.png").read_bytes(),b"image")

    def test_action_validation(self):
        with self.assertRaises(ValueError):g.action({"action":"mapping","map":"new"})
        with self.assertRaises(ValueError):g.action({"action":"race","map":"test0","confirm":True})
        with self.assertRaises(ValueError):g.action({"action":"reset","confirm":True})
        with self.assertRaises(ValueError):g.action({"action":"stop"})
        with patch.object(g,"start",return_value={"message":"mock"}) as start:
            g.action({"action":"mapping","map":"new","confirm":True})
            self.assertEqual(start.call_count,2)
            self.assertEqual(start.call_args.args[0],"mapping")

    def test_http_auth(self):
        http=g.ThreadingHTTPServer(("127.0.0.1",0),g.Handler)
        t=threading.Thread(target=http.serve_forever,daemon=True);t.start()
        url=f"http://127.0.0.1:{http.server_port}"
        try:
            with urllib.request.urlopen(url+"/api/state") as r:
                self.assertTrue(json.load(r)["built"])
            bad=urllib.request.Request(url+"/api/action",data=b'{}',method="POST")
            with self.assertRaises(urllib.error.HTTPError) as e:urllib.request.urlopen(bad)
            self.assertEqual(e.exception.code,403)
            req=urllib.request.Request(url+"/api/action",data=b'{"action":"stop"}',method="POST",
                    headers={"Origin":url,"X-JSND-Token":g.TOKEN,"Content-Type":"application/json"})
            with self.assertRaises(urllib.error.HTTPError) as e:urllib.request.urlopen(req)
            self.assertEqual(e.exception.code,400)
        finally:
            http.shutdown();http.server_close();t.join()

if __name__=="__main__":unittest.main()
