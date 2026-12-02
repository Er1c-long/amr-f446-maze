import unittest
from protocol import parse_line,goto_command

class ProtocolTests(unittest.TestCase):
    def test_pose(self):
        kind,p=parse_line('P,100,10,-20,1571,1,0,0,1400,10,1000,0,0,250,0')
        self.assertEqual(kind,'P');self.assertEqual(p['y_mm'],-20);self.assertEqual(p['target_y_mm'],1400)
    def test_lidar(self):
        kind,(start,d)=parse_line('L,324,'+','.join(['1250']*36))
        self.assertEqual(start,324);self.assertEqual(len(d),36)
    def test_invalid(self):
        for s in ['', 'P,1,2', 'L,350,'+','.join(['1']*36), 'L,0,'+','.join(['-1']*36)]:
            with self.assertRaises(ValueError):parse_line(s)
    def test_command(self):
        self.assertEqual(goto_command(.7,-.7),b'GOTO 0.7000 -0.7000\n')
        for x in ('nan','inf',2.1):
            with self.assertRaises(ValueError):goto_command(x,0)

if __name__=='__main__':unittest.main()
