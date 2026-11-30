**适用的环境是Jetson AGX Orin + Ubuntu20.04。**

> **版本（2026-11-30 核对，分支 `feature/hunter-se`）：dora 1.1.0。** 命令行 `dora`、Python 包 `dora-rs`（Python 节点和 `dora up` 的守护进程用同一个 venv）和 C 节点 API（`libdora_node_api_c.a` + `node_api.h`，C++ 节点链接它）三者必须是同一个版本。以前这里写的 1.0.0 已经过时。依赖的完整清单、构建和自测命令见 `docs/INTEGRATION.md` 第 2、3 节；车型包（仓库外的车）见第 9 节。


## Dora安装
```shell
# 1. Rust 工具链（编 C 节点 API 用；dora 1.0 起要 Rust >= 1.95，Xavier 编 1.1.0 用的是 1.98.1）
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
rustup update stable
# 2. 命令行和 Python 节点 API：Python 3.11+ 的 venv 里装（dora up 的守护进程用这个 venv 跑 Python 节点）
#   Ubuntu 20.04 默认 python 太老：用 conda / uv 装一个 3.11（命令行也可以 cargo install dora-cli --version 1.1.0 --locked）
python3.11 -m venv ~/dora-venv && source ~/dora-venv/bin/activate
pip install dora-rs-cli==1.1.0 dora-rs==1.1.0 numpy pyarrow pyyaml pytest
# 3. C 节点 API v1.1.0（C++ 节点要链接它）
git clone --depth 1 -b v1.1.0 https://github.com/dora-rs/dora.git dora-1.1.0
cd dora-1.1.0 && cargo build --release --locked -p dora-node-api-c && cd ..
# 4. 放到一个目录，构建时用 -DDORA_ROOT=<目录> 指给 CMake（不给时用仓库的 third_party/dora）
mkdir -p third_party/dora/lib third_party/dora/include
cp dora-1.1.0/target/release/libdora_node_api_c.a third_party/dora/lib/
cp dora-1.1.0/apis/c/node/node_api.h third_party/dora/include/
dora --version   # dora-cli 1.1.0
```

## 第三方库

```shell
# 不装 ROS（Dora Nav 不依赖 ROS）：PCL、Eigen、yaml-cpp、Boost、OpenCV、Ceres、TBB、spdlog、fmt、gflags/glog、googletest 用 apt 装
sudo apt install libpcl-dev libeigen3-dev libyaml-cpp-dev libboost-all-dev libopencv-dev libceres-dev libtbb-dev libspdlog-dev libfmt-dev libgflags-dev libgoogle-glog-dev libgtest-dev
# Livox-SDK
cd third_party/Livox-SDK2
mkdir build && cd build
cmake .. && make -j${nproc} && sudo make install
###########
# ndt_omp
cd third_party/ndt_omp
mkdir build && cd build
cmake .. && make -j${nproc} && sudo make install
#########
# serial
cd third_party/serial
mkdir build && cd build
cmake .. && make -j${nproc} && sudo make install
########
# g2o库
git clone https://github.com/RainerKuemmerle/g2o.git
cd g2o
mkdir build && cd build
cmake .. && make -j${nproc} && sudo make install
########
sudo apt install nlohmann-json3-dev #json库
sudo apt-get install -y  libpcap-dev  #pcap库(rslidar)
sudo apt install libasio-dev  #asio库(ranger底盘)
sudo apt-get install libgoogle-glog-dev #(lightling-lm)
########
# 下面三个 docs/INTEGRATION.md 第 2 节也列了（Xavier 的 scripts/build_deps.sh 就是这样装的，装进同一个前缀，构建时给 CMAKE_PREFIX_PATH）
# libpcap 1.10.5（rslidar）：https://www.tcpdump.org/release/libpcap-1.10.5.tar.xz，cmake -DDISABLE_DBUS=ON -DDISABLE_RDMA=ON -DBUILD_WITH_LIBNL=OFF -DBUILD_SHARED_LIBS=ON
# small_gicp（super_lio）：https://github.com/koide3/small_gicp，cmake -DBUILD_HELPER=ON -DBUILD_WITH_OPENMP=ON -DBUILD_WITH_TBB=ON
# kiss_matcher（loc_refine）：https://github.com/MIT-SPARK/KISS-Matcher，cmake -S cpp/kiss_matcher -DUSE_SYSTEM_TBB=ON -DUSE_SYSTEM_EIGEN3=ON
# g2o 用 tag 20241228_git（git clone -b 20241228_git ...），-DG2O_BUILD_APPS=OFF -DG2O_BUILD_EXAMPLES=OFF -DBUILD_UNITTESTS=OFF
```

## rerun(源码编译安装)
```shell
#预先在系统中装好apache-arrow
wget https://github.com/apache/arrow/releases/download/apache-arrow-18.0.0/apache-arrow-18.0.0.tar.gz
tar -zxvf apache-arrow-18.0.0.tar.gz
cd apache-arrow-18.0.0/cpp
mkdir build && cd build
cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/usr/local \
  -DARROW_BUILD_TESTS=OFF \
  -DARROW_BUILD_EXAMPLES=OFF \
  -DARROW_BUILD_BENCHMARKS=OFF \
  -DARROW_FLIGHT=OFF \
  -DARROW_PYTHON=OFF \
  -DARROW_CUDA=OFF
make -j${nproc}
sudo make install
##########################
#接着再安装rerun
wget https://github.com/rerun-io/rerun/releases/download/0.31.2/rerun_cpp_sdk.zip   #下载rerun源码
unzip rerun_cpp_sdk.zip
cd rerun_cpp_sdk
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release -DRERUN_DOWNLOAD_AND_BUILD_ARROW=OFF
#如果上面这一步骤报错，Arrow::arrow_shared这个导入目标不是全局可见，在cmake的131行上方添加
#set_target_properties(Arrow::arrow_shared PROPERTIES IMPORTED_GLOBAL TRUE)
cmake --build build --config Release --target rerun_sdk
sudo cmake --install build
##########################

pip install rerun-sdk #安装命令行
#如果直接安装失败的话，可能是由于Ubuntu20的原因，python版本过低。
#安装conda，新建一个python>= 3.10的环境即可。
```

## 部分编译问题解决方法

### lightning_lm_mapping找不到glog

这好像是由于orin是arm架构的原因，sudo apt install安装后没有生成.cmake让find_package找到。

打开`modules/mapping/lightning_lm_mapping/CMakeLists.txt`进行以下修改：

```shell
find_package(GLOG REQUIRED)替换为
				↓
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLOG REQUIRED libglog)
########################################
新增link_directories(${GLOG_LIBRARY_DIRS})
########################################
两处链接库，把glog替换为${GLOG_LIBRARIES}
```

### rerun可视化节点报错，且内容和源码编译时的一致

在根目录CMAKE的find_package部分，显式查找 Arrow 并将其目标标记为全局：

```shell
find_package(Arrow REQUIRED)
if(TARGET Arrow::arrow_shared)
    set_target_properties(Arrow::arrow_shared PROPERTIES IMPORTED_GLOBAL TRUE)
endif()
```

### 链接库的问题

最简单的方法就是在每个节点的`target_link_libraries`中加上`rt dl`

另外，lightning-lim节点还需要单独加上`tbb`

### HDL定位节点报错

把`modules/localization/hdl_localization_dora/src/json_serialization.cpp`，`modules/localization/hdl_localization_dora/src/json_serialization.hpp`，`modules/localization/hdl_localization_dora/src/hdl_localization_dora_node.cpp`中std::make_shared<...>替换为boost::make_shared<...>。

同时`json_serialization.hpp`还需添加头文件`#include <boost/make_shared.hpp>`。

### 部分文件夹需要先手动创建(预留为空，无法被git识别)
```shell
mkdir -p tools/map_trans/data/input tools/map_trans/data/output
mkdir -p third_party/dora/lib third_party/dora/include
mkdir -p maps/pcd maps/pgm
mkdir modules/mapping/maps
```
### 编译运行
```shell
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDORA_ROOT=<dora C API 目录> -DCMAKE_PREFIX_PATH=<第三方库前缀>
cmake --build build -j<N>
(cd build && ctest -j<N>)
# 导航数据流不再手写：由机器人档案生成（docs/ROBOT_PROFILE.md），再用协调模式启动
python3 tools/profile/render.py --robot <车> --site <场地>      # 写 apps/<apps_dir>/<dataflow_name>.gen.yml 和 gen/
dora up
cd apps/<apps_dir> && dora start <dataflow_name>.gen.yml --name <dataflow_name> --detach
dora list                                  # 状态；节点日志在数据流旁边的 out/<uuid>/log_<节点>.jsonl
dora stop --name <dataflow_name>
# 开机自启：apps/common/README.md；仓库外的车（车型包，从工作区启动）：docs/INTEGRATION.md 第 9 节
```