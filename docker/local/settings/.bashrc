# ~/.bashrc for the DIT fleet exam container

[ -z "$PS1" ] && return

HISTCONTROL=ignoreboth
HISTSIZE=5000
shopt -s histappend checkwinsize

PS1='\[\e[1;32m\]\u@fleet-exam\[\e[0m\]:\[\e[1;34m\]\w\[\e[0m\]\$ '

alias ls='ls --color=auto'
alias ll='ls -alF'
alias grep='grep --color=auto'

if [ -f /usr/share/bash-completion/bash_completion ]; then
  . /usr/share/bash-completion/bash_completion
fi

WS=/home/user/dit-fleet-exam-ws

source /opt/ros/humble/setup.bash
[ -f $WS/install/local_setup.bash ] && source $WS/install/local_setup.bash

alias build='cd $WS && colcon build --symlink-install --parallel-workers 2 && source install/local_setup.bash'
alias cbs='colcon build --symlink-install --packages-select'
alias world='ros2 launch fleet_sim world_launch.py'
