#!/usr/bin/bash
# Build against the 10.1 toolchain for both runtime versions.
set -euo pipefail
build=${1:?Specify a camera source and build directory}
cd "$(dirname "$0")/../.."
flags=(-std=c++17 -O2 -g0 -DQCOM2=1 -I. -Imsgq_repo -Imsgq_repo/msgq -Ithird_party/opencl/include -Ithird_party/linux/include -Ithird_party/libyuv/include -I/usr/local/include -I/usr/include/eigen3)
objects=()
for src in "$build"/system/camerad/{main,cameras/camera_{common,qcom2,util},sensors/{ar0231,ox03c10,os04c10}}.cc; do
  out="$build/$(basename "$src").o"
  clang++ "${flags[@]}" -c "$src" -o "$out"
  objects+=("$out")
done
# Same schema and messaging objects as the recovered native UI build.
objects+=(.native-build/{clutil,common_util,gpio,params,ratekeeper,swaglog,watchdog,json11,socketmaster,ipc,msgq,event,impl_msgq,impl_zmq,impl_fake,visionipc,visionipc_client,visionipc_server,visionbuf,visionbuf_ion,car.capnp,log.capnp,custom.capnp,legacy.capnp}.o)
clang++ -no-pie "${objects[@]}" third_party/libyuv/larch64/lib/libyuv.a -o "$build/camerad" -L/usr/local/lib -ljpeg -lOpenCL -lzmq -lcapnp -lkj -lpthread -latomic -lcrypto
