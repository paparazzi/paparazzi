import venv
import os
import sys
import subprocess
import argparse
import shutil

ENV_NAME = 'pprzEnv'


def run(args):
    failed = False
    if args.clean:
        if os.path.exists(ENV_NAME):
            print("Cleaning previous venv.")
            shutil.rmtree(ENV_NAME)
        else:
            print("No previous venv to clean.")

    print("Creating a virtual environment for Paparazzi...")
    venv.create(ENV_NAME, with_pip=True, system_site_packages=args.system)

    # Update pip
    cmd = [f'./{ENV_NAME}/bin/pip', 'install', '--upgrade', 'pip', 'setuptools', 'wheel']
    result = subprocess.run(cmd, check=False)
    if result.returncode:
        print("Failed to update pip!")

    # do pip cache purge
    cmd = [f'./{ENV_NAME}/bin/pip', 'cache', 'purge']
    result = subprocess.run(cmd, check=False)
    if result.returncode:
        print("Failed to purge pip cache!")

    # installing requirements
    cmd = [f'./{ENV_NAME}/bin/pip', 'install', '-r' , 'requirements.txt']
    result = subprocess.run(cmd, check=False)
    if result.returncode:
        print("Failed to install requirements!")
        failed = True
    else:
        print("Requirements successfully installed.")

    cmd = ["git", "submodule", "update", "--init", "./sw/ext/pprzlink"]
    result = subprocess.run(cmd, check=False)
    if result.returncode:
        print("Failed to update submodule pprzlink!")
        failed = True

    # installing pprzlink
    print("Installing pprzlink...")
    cmd = [f'./{ENV_NAME}/bin/pip', 'install', '-e' , 'sw/ext/pprzlink/lib/v2.0/python']
    result = subprocess.run(cmd, check=False)
    if result.returncode:
        print("Failed to install pprzlink!")
        failed = True
    else:
        print("pprzlink successfully installed.")
    
    if not os.path.exists(f'./{ENV_NAME}/bin/calibrate.py'):
        os.symlink('../../sw/tools/calibration/calibrate.py', f'./{ENV_NAME}/bin/calibrate.py')

    # a non-zero exit status, so that install.sh --venv stops instead of reporting success
    return not failed


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="This script will setup the python environment for Paparazzi")
    parser.add_argument('-s', '--system', action='store_true', help="Use system site packages.")
    parser.add_argument('-c', '--clean', action='store_true', help="Delete the previous virtual environment before recreating it.")
    args = parser.parse_args()

    sys.exit(0 if run(args) else 1)
