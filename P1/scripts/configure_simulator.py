#!/usr/bin/env python3
"""Select the scenario for the standard f1tenth_gym_ros bridge launch file."""
import argparse
import os
from pathlib import Path
import shutil
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=['static', 'overtaking'])
    scenario = parser.parse_args().scenario
    template = Path(__file__).resolve().parents[1] / 'config' / 'simulator.yaml'
    template_text = template.read_text()
    settings = yaml.safe_load(template_text)['bridge']['ros__parameters']
    map_path = (template.parent / settings['map_path']).resolve()
    map_path.with_suffix('.png').resolve(strict=True)
    map_path.with_suffix('.yaml').resolve(strict=True)
    settings['map_path'] = str(map_path)
    if scenario == 'static':
        settings.update(num_agent=1, sx=0.0, sy=0.0)

    share = Path(get_package_share_directory('f1tenth_gym_ros'))
    target = (share / 'config' / 'sim.yaml').resolve(strict=True)
    original = target.read_text()
    config = yaml.safe_load(original)
    params = config['bridge']['ros__parameters']
    if any(params.get(key) != value for key, value in settings.items()):
        backup = target.with_name('sim.yaml.before_zandvoort')
        if not backup.exists():
            shutil.copy2(target, backup)
        params.update(settings)
        header = template_text.partition('bridge:')[0]
        with tempfile.NamedTemporaryFile(mode='w', dir=target.parent, delete=False) as stream:
            temp = Path(stream.name)
        try:
            temp.write_text(header + yaml.safe_dump(config, sort_keys=False))
            shutil.copymode(target, temp)
            os.replace(temp, target)
        finally:
            temp.unlink(missing_ok=True)
        print(f'Saved the simulator configuration. Original settings: {backup}')
    print(f'{scenario.capitalize()} scenario ready. Start or restart gym_bridge_launch.py.')


if __name__ == '__main__':
    main()
