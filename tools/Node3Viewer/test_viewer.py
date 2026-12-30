import unittest
from viewer import Parser, layout, color


class ViewerTests(unittest.TestCase):
    packet = (b'[GRID] 155533 ms seq=127 good=56/64 read=40592 us raw index 0..63\n'
              + b'  264  260  285  --   217  212  103   77\r\n'*8)

    def test_fragmented(self):
        p = Parser()
        frames = [f for byte in self.packet for f in p.feed(bytes([byte]))]
        self.assertEqual(len(frames),1)
        self.assertEqual(frames[0].values[3],None)
        self.assertEqual(frames[0].values[63],77)
        self.assertEqual(frames[0].read_us,40592)

    def test_recovery(self):
        p = Parser()
        data = self.packet[:-40] + b'\n' + self.packet.replace(b'56/64',b'63/64') + self.packet
        self.assertEqual(len(list(p.feed(data))),1)
        self.assertEqual(p.errors,2)

    def test_missing(self):
        p = Parser()
        data = self.packet.split(b'\n')[0].replace(b'56/64', b'0/64') + b'\n' + (b'  -- '*8+b'\n')*8
        self.assertEqual(list(p.feed(data))[0].values,(None,)*64)
        self.assertNotEqual(color(None,500),color(0,500))
        self.assertEqual(color(500,500),color(1999,500))

    def test_orientation(self):
        self.assertEqual(layout(0,False),list(range(64)))
        self.assertEqual(layout(1,False)[0],56)
        self.assertEqual(layout(0,True)[0],7)
        for r in range(4):
            for mirror in (False,True):
                self.assertEqual(sorted(layout(r,mirror)),list(range(64)))


if __name__=='__main__':
    unittest.main()
