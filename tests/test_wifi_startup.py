"""Exercise boot decisions without changing the host's networking."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / 'startup_mxck.sh'


class WifiStartupTest(unittest.TestCase):
    def run_startup(self, scenario):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            commands = {
                'hostname': '#!/bin/bash\necho mxck0042\n',
                'sleep': '#!/bin/bash\nexit 0\n',
                'nmcli': '''#!/bin/bash
printf '%s\\n' "$*" >> "$TEST_ROOT/calls"
case "$*" in
  '-t -f DEVICE,TYPE device status') echo 'wlan-test:wifi';;
  '-t -f UUID,TYPE connection show') printf 'client:802-11-wireless\\nap:802-11-wireless\\n';;
  '-g 802-11-wireless.mode connection show uuid client') echo infrastructure;;
  '-g 802-11-wireless.mode connection show uuid ap') echo ap;;
  '--wait 20 connection up uuid client ifname wlan-test') touch "$TEST_ROOT/client";;
esac
''',
                'curl': '''#!/bin/bash
if [[ $SCENARIO == online || ( $SCENARIO == saved && -f $TEST_ROOT/client ) ]]; then
    echo 204
elif [[ $* == *generate_204* ]]; then
    echo 302
else
    echo '<html>Accept the Wi-Fi terms</html>'
fi
''',
            }
            for name, body in commands.items():
                path = root / name
                path.write_text(body)
                path.chmod(0o755)
            env = dict(os.environ, PATH=f'{root}:/usr/bin:/bin', TEST_ROOT=directory, SCENARIO=scenario)
            subprocess.run(['bash', str(SCRIPT)], env=env, check=True, capture_output=True, text=True)
            return (root / 'calls').read_text()

    def test_existing_internet_keeps_connection(self):
        self.assertNotIn('connection up', self.run_startup('online'))

    def test_saved_network_with_internet_avoids_hotspot(self):
        calls = self.run_startup('saved')
        self.assertIn('connection up uuid client ifname wlan-test', calls)
        self.assertNotIn('connection up mxck0042-hotspot', calls)

    def test_captive_portal_starts_car_hotspot(self):
        calls = self.run_startup('portal')
        self.assertIn('connection up mxck0042-hotspot ifname wlan-test', calls)
        self.assertNotIn('connection up uuid ap', calls)


if __name__ == '__main__':
    unittest.main()
