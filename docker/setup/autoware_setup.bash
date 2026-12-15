# Installed as $HOME/autoware/install/setup.bash inside the container.
# The project's shell runners `source "$HOME/autoware/install/setup.bash"`;
# this wrapper keeps them unchanged: the Autoware 1.9.0 image underlay, then
# the overlay holding the patched autoware_carla_interface, which must win.
# shellcheck source=/dev/null
source /opt/autoware/setup.bash
# shellcheck source=/dev/null
source /opt/project_underlay/install/local_setup.bash
# The native host gets /opt/acados/lib from ~/.bashrc. libacados.so has no
# RUNPATH, so path_optimizer's libacados -> qpOASES_e/hpipm/blasfeo chain only
# resolves with it on the loader path. Add it only when the image ships acados;
# check_container.py (stack_component_libraries) verifies the result by dlopen.
if [[ -d /opt/acados/lib ]]; then
  case ":${LD_LIBRARY_PATH:-}:" in
    *":/opt/acados/lib:"*) ;;
    *) export LD_LIBRARY_PATH="/opt/acados/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}" ;;
  esac
fi
