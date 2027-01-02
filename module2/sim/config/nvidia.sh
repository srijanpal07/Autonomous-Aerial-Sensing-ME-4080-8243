# The course laptops have two graphics chips. Draw on the faster one, the NVIDIA card.
# (Does nothing on a computer without one.)   Used by module2 and module2_drone.
if nvidia-smi >/dev/null 2>&1 && [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ]; then
  export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi
