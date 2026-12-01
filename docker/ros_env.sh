# Sourced by every bash (interactive via ~/.bashrc, non-interactive via BASH_ENV).
# shellcheck shell=bash
[ -f /opt/ros/jazzy/setup.bash ] && . /opt/ros/jazzy/setup.bash
[ -f "$HOME/ws/install/setup.bash" ] && . "$HOME/ws/install/setup.bash"

# ccache for colcon builds
export CMAKE_C_COMPILER_LAUNCHER=ccache CMAKE_CXX_COMPILER_LAUNCHER=ccache

case $- in
  *i*)
    [ -f /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash ] && \
      . /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash
    [ -f /usr/share/bash-completion/bash_completion ] && . /usr/share/bash-completion/bash_completion
    alias cb='colcon build --symlink-install --event-handlers console_cohesion+'
    alias cbs='colcon build --symlink-install --packages-select'
    alias ct='colcon test && colcon test-result --verbose'
    alias rdi='rosdep install --from-paths src --ignore-src -r -y'
    alias src='. ~/ws/install/setup.bash'
    PS1='\[\e[1;36m\](amr-dev)\[\e[0m\] \[\e[1;32m\]\u\[\e[0m\]:\[\e[1;34m\]\w\[\e[0m\]\$ '
    ;;
esac
