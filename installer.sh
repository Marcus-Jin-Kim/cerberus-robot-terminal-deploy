#!/usr/bin/env bash
# this script installs everything for cerberus to run on the robot
# change directory into the the script main directory

# # Source - https://stackoverflow.com/a/246128
# Posted by dogbane, modified by community. See post 'Timeline' for change history
# Retrieved 2026-12-02, License - CC BY-SA 4.0

SCRIPT_DIR=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )

cd "$SCRIPT_DIR"

echo "$PWD"

if ! sudo -v; then
    print_error "Sudo command failed. Please ensure you have sudo privileges. "
    print_error "installation failed."
    exit 1
fi

RED='\e[1;31m'
GREEN='\e[1;32m'
CYAN='\e[1;36m'
NC='\e[0m'

print_error() {
    printf "\n"
    printf "${RED}[installer.sh] $1 ${NC}\n"
}

print_info() {
    printf "\n"
    printf "${CYAN}[installer.sh] $1 ${NC}\n"
}

print_success() {
    printf "\n"
    printf "${GREEN}[installer.sh] $1 ${NC}\n"
}

check_system() {
    print_info "checking the platform..."

    WSMB="RPI"
    WSHOME="/home/ws"
    WSROBOTDIRNAME="ugv_rpi"
    echo "$(dirname -- "$SCRIPT_DIR")"
    local current_dir="$(dirname -- "$SCRIPT_DIR")" # ---> this points to one directory above the current directory

    if [ "$current_dir" == "/home/jetson" ]; then
        print_info "Im on a jetson board, making symlink /home/ws to be linked to /home/jetson"
        WSMB="JETSON"
        WSHOME="/home/jetson"
        WSROBOTDIRNAME="ugv_jetson"

        if [ ! -d /home/ws ]; then
            sudo ln -s /home/jetson /home/ws
        else
            print_error "/home/ws already exists. Please remove it if it's not a symlink to /home/jetson."
            print_error "installation failed."
            exit 1
        fi    
    elif [ "$current_dir" == "/home/ws" ]; then
        print_info "I'm probably on raspberry pi"    
    else
        print_error "Please run this script from /home/jetson (for Jetson boards) or /home/ws (for Raspberry Pi)."
        print_error "installation failed."
        exit 1
    fi

    echo $WSMB > WSMB # write the current WSMB value to the WSMB file
    echo $WSHOME > WSHOME # write the current WSHOME value to the WSHOME file
    echo $WSROBOTDIRNAME > WSROBOTDIRNAME # write the current WSROBOTDIRNAME value to the WSROBOTDIRNAME file
}

if [ -f WSMB ]; then
    print_info "Reading WSMB from file..."
else
    print_info "Generating platform WSMB"
    check_system
fi

WSMB="$(cat WSMB)"
WSHOME="$(cat WSHOME)"
WSROBOTDIRNAME="$(cat WSROBOTDIRNAME)"


# I think we should remove this because now it functions like a universal install script but
# whoever runs this should clone it from the git repo anyway so I think we should skip it.... --- Punn
#
# -------------------------------------------------------------------------------------------------------------------------------------------------
#
# check cb_robot_ssh is in the same directory
# if [ ! -f ./cb_robot_ssh ]; then
#     print_error "cb_robot_ssh not found in the current directory. Please make sure cb_robot_ssh is in the same directory as this script."
#     print_error "if you don't know how then read the github tutorial on how to make a ssh key. You need this to clone the git repo."
#     print_error "installation failed."
#     exit 1
# fi
#
# chmod 600 ./cb_robot_ssh
# mkdir -p "$HOME/.ssh"
# chmod 700 "$HOME/.ssh"
# cp ./cb_robot_ssh $HOME/.ssh/id_rsa
#
# # export GIT_SSH_COMMAND="ssh -i $(pwd)/cb_robot_ssh -o IdentitiesOnly=yes -o StrictHostKeyChecking=no"
# # clone cb repo and run install ros script using cb_robot_ssh as ssh key
# print_info "cloning cb from git"
# git clone git@github.com:Marcus-Jin-Kim/cerberus-robot-terminal-deploy.git cb
# cd cb
# echo "chdir to cb .. $(pwd)"
#
# -------------------------------------------------------------------------------------------------------------------------------------------------

# generate uuid
# install uuid-runtime first
# geneate uuid for the robot
if [ ! -f ROBOT_UUID ]; then
    print_info "generating UUID for this robot!"
    sudo apt install uuid-runtime
    ROBOT_UUID=$(uuidgen)
    echo $ROBOT_UUID > ROBOT_UUID
else
    print_info "ROBOT_UUID file already exists. Skipping UUID generation."
fi


# give permission to run the shell and python script
# cb/
chmod +x *.sh
chmod +x *.py
chmod +x cb_docker_tools/*.sh

# prep python env for running terminal script
# cb/
print_info "preparing python environment..."
python -m venv cerberus
source cerberus/bin/activate
pip install -r requirements.txt
deactivate

# sudo apt install python3-yaml ---> this is from when we don't have python environment, now we just make one up, see above

# prepping terminal server
print_info "preparing terminal program python environment..."
cd cb_terminal_server
python -m venv cb-env
source cb-env/bin/activate
pip install -r requirements.txt
deactivate
cd ..

# install everything in ros
print_info "preparing ros2 program and environment..."
cd ugv_ws_patch
cp -arv ugv_ws/ $WSHOME/
chmod +x ./install_ros.sh
./install_ros.sh

print_success "installation complete!"
