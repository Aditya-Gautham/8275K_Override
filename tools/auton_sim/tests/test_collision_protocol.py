"""No hardware/USB: attack the real host bridge using a deliberately broken peer."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

HERE=Path(__file__).resolve().parents[1]
PEER=r'''
const {spawn}=require('node:child_process');
const child=spawn(process.argv[1],[],{stdio:['ignore','pipe','pipe','pipe','pipe']});
const mode=process.argv[2];child.stdout.pipe(process.stdout);child.stderr.pipe(process.stderr);
child.stdio[4].on('error',()=>{});
child.stdio[3].once('data',()=>{
  if(mode==='disconnect')child.stdio[4].end();
  else if(mode==='partial')child.stdio[4].write('OK 1 0');
  else child.stdio[4].write(mode+'\n');
});
child.on('close',code=>{process.exitCode=code;});
'''

class CollisionProtocolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder=tempfile.TemporaryDirectory();cls.binary=Path(cls.folder.name)/'bridge'
        subprocess.run([shutil.which('clang++') or 'g++','-std=c++20','-I',str(HERE/'host'),
                        str(HERE/'tests/collision_bridge_fixture.cpp'),'-o',str(cls.binary)],check=True,capture_output=True)
    @classmethod
    def tearDownClass(cls):cls.folder.cleanup()

    def test_valid_reply_and_explicit_failures_no_fallback(self):
        for reply in ['OK 1 0.1 0 0 20 0 0 0 0','OK 2 0 0 0 0 0 0 0 0',
                      'OK 1 nan 0 0 0 0 0 0 0','OK 1 0 0 0 0 inf 0 0 0',
                      'OK 1 0 0 0 0 0 0 0 .2','nonsense','ERR physics failed','disconnect','partial']:
            with self.subTest(reply=reply):
                r=subprocess.run(['node','-e',PEER,str(self.binary),reply],text=True,capture_output=True,timeout=10)
                valid=reply.startswith('OK 1 0.1 ')
                self.assertEqual(r.returncode,0 if valid else 3,r.stdout+r.stderr)
                self.assertIn('SUCCESS' if valid else 'FAULT',r.stdout)
                if reply=='partial':self.assertIn('timed out',r.stdout)

if __name__=='__main__':unittest.main()
