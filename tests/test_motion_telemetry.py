"""Host test for the actual motion packet layout and send_motion() calculation."""
from pathlib import Path
import subprocess
import tempfile
import unittest


class MotionPacket(unittest.TestCase):
    def test_diagonal_wheel_motion(self):
        src = (Path(__file__).resolve().parents[1] / 'application/robot_comm.c').read_text()
        def declaration(name):
            end = src.index('} ' + name + ';') + len('} ' + name + ';')
            return src[src.rindex('typedef struct', 0, end):end]

        start = src.index('static void send_motion(void)\n{')
        fn = src[start:src.index('\n}', start)+2]
        code = r'''
#include <stdint.h>
#include <assert.h>
#include <math.h>
#pragma pack(push, 1)
''' + declaration('robot_comm_header_t') + '\n' + declaration('robot_comm_motion_packet_t') + r'''
#pragma pack(pop)
_Static_assert(sizeof(robot_comm_motion_packet_t) == 22, "motion packet size");
typedef struct {float vx, vy, wz;} chassis_move_t;
static chassis_move_t sample;
static robot_comm_motion_packet_t motion_packet;
static int sent;
static const chassis_move_t *get_chassis_move_point(void) { return &sample; }
static uint32_t HAL_GetTick(void) { return 1234; }
static void send_packet(void *p, uint16_t n) {
    assert(p == &motion_packet && n == 22);
    sent++;
}
''' + fn + r'''
int main(void) {
    const float cases[][3] = {{0,0,0}, {1,0,0}, {0,-1,0}, {0,0,1}, {-.25f,.3f,-.7f}};
    for (int i=0;i<5;i++) {
        const float *v = cases[i];
        sample = (chassis_move_t){v[0]*sqrtf(.5f),v[1]*sqrtf(.5f),v[2]};
        chassis_move_t before = sample;
        send_motion();
        assert(sent == i+1 && motion_packet.timestamp == 1234);
        assert(fabsf(motion_packet.data.vx-v[0]) < 1e-6f);
        assert(fabsf(motion_packet.data.vy-v[1]) < 1e-6f);
        assert(motion_packet.data.wz == v[2]);
        assert(sample.vx==before.vx && sample.vy==before.vy && sample.wz==before.wz);
    }
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / 'test_motion'
            subprocess.run(['cc', '-Wall', '-Werror', '-std=c11', '-x', 'c', '-',
                            '-lm', '-o', str(exe)], input=code, text=True, check=True)
            subprocess.run([exe], cwd=tmp, check=True)


if __name__ == '__main__':
    unittest.main()
