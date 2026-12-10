# apollo-e2e Installation (Package Management)

`apollo-e2e` is based on Apollo 12.0. Installation and compilation use the Apollo 12
package-management toolchain, `aem` + `buildtool`. The legacy `dev_start.sh`,
`dev_into.sh`, and `apollo.sh` scripts are no longer used.

## Step 1: Prepare the host environment

`apollo-e2e` is compiled and run inside a Docker container. The host first needs Ubuntu,
Docker, the NVIDIA GPU driver, and NVIDIA Container Toolkit.

### 1. Install Ubuntu Linux

Ubuntu 18.04, 20.04, and 22.04 (x86_64), and Ubuntu 20.04 (aarch64), are supported.
Ubuntu 20.04 or 22.04 is recommended for CARLA co-simulation. See the
[official installation guide](https://ubuntu.com/tutorials/install-ubuntu-desktop).

Update the system after installation:

```bash
sudo apt-get update
sudo apt-get upgrade
```

> Note: the update requires a network connection.

### 2. Install Docker Engine

Apollo requires Docker 19.03 or newer. Follow
[Install Docker Engine on Ubuntu](https://docs.docker.com/engine/install/ubuntu/),
or use the Apollo installation script:

```bash
wget http://apollo-pkg-beta.bj.bcebos.com/docker_install.sh
bash docker_install.sh
```

The script may run several steps. Follow its prompts, then confirm Docker is available:

```bash
sudo docker info
```

### 3. Install the NVIDIA GPU driver

Skip this section if you only build CPU modules such as planning and control. GPU support
is required for perception, DreamView+ 3D visualization, and CARLA co-simulation.

`apollo-e2e` (Apollo 12.0) requires CUDA 11.8 or newer. A driver version of 520.61.05 or
newer is recommended. See the
[NVIDIA CUDA release notes](https://docs.nvidia.com/cuda/cuda-toolkit-release-notes/index.html)
for version compatibility.

The following combinations have been tested:

| GPU series | Tested GPU | Driver version | CUDA version |
| --- | --- | --- | --- |
| GeForce 10 Series | GeForce GTX 1080 | 535.183.01 | 11.8 |
| GeForce RTX 20 Series | GeForce RTX 2070 SUPER | 550.127.05 | 11.8 |
| GeForce RTX 30 Series | GeForce RTX 3090 | 525.147.05 | 11.8 |
| GeForce RTX 30 Series | GeForce RTX 3060 | 550.127.05 | 11.8 |
| GeForce RTX 40 Series | GeForce RTX 4080 | 550.127.05 | 11.8 |

Download the driver from the [NVIDIA driver page](https://www.nvidia.cn/drivers/lookup/).
Using `NVIDIA-Linux-x86_64-535.179.run` as an example:

```bash
sudo chmod 777 NVIDIA-Linux-x86_64-535.179.run
sudo ./NVIDIA-Linux-x86_64-535.179.run
```

You can also install it from the distribution packages. For Ubuntu 22.04:

```bash
sudo apt-get update
sudo apt-get install -y nvidia-driver-535
sudo reboot
```

Check the installation:

```bash
nvidia-smi
```

The driver is installed when the command shows the GPU model, driver version, and CUDA version.

> Note: a virtual machine cannot install the GPU driver. For GPU support in WSL, see the NVIDIA documentation.

### 4. Install NVIDIA Container Toolkit

GPU access inside the container requires NVIDIA Container Toolkit. Add its repository:

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit
```

Configure the NVIDIA runtime and restart Docker:

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

Confirm the configuration:

```bash
docker info | grep -i runtime
```

The output should include `nvidia`. You can also verify GPU access with a temporary container:

```bash
sudo docker run --rm --gpus all nvidia/cuda:11.8.0-base-ubuntu22.04 nvidia-smi
```

The setup is working when `nvidia-smi` prints normally.

## Step 2: Install aem

If Apollo Environment Manager is not already installed on the host:

```bash
sudo apt-get update
sudo apt-get install ca-certificates curl gnupg

sudo install -m 0755 -d /etc/apt/keyrings
curl -fsSL https://apollo-pkg-beta.cdn.bcebos.com/neo/beta/key/deb.gpg.key \
  | sudo gpg --dearmor -o /etc/apt/keyrings/apolloauto.gpg
sudo chmod a+r /etc/apt/keyrings/apolloauto.gpg

echo \
  "deb [arch="$(dpkg --print-architecture)" signed-by=/etc/apt/keyrings/apolloauto.gpg] https://apollo-pkg-beta.cdn.bcebos.com/apollo/core"\
  $(. /etc/os-release && echo "$VERSION_CODENAME") "main" \
  | sudo tee /etc/apt/sources.list.d/apolloauto.list

sudo apt-get update
sudo apt install apollo-neo-env-manager-dev --reinstall
```

Confirm the installation:

```bash
aem -h
```

## Step 3: Clone apollo-e2e

```bash
git clone https://github.com/ApolloAuto/apollo-e2e
cd apollo-e2e
```

This directory is the Apollo workspace; run the following commands from it.

## Step 4: Start and enter the environment container

```bash
# Detect x86_64 or aarch64 and switch .env, .workspace.json, and .buildtool.conf
bash setup.sh

# Start the container
aem start

# Enter the container
aem enter
```

## Step 5: Build and install dependencies

Run the following command in `/apollo` inside the container:

```bash
buildtool build
```

This installs dependencies and compiles the source according to `core/cyberfile.xml` and
the package `cyberfile.xml` files. The first build takes a long time. Narrow the scope when
changing only one area:

```bash
# CARLA co-simulation bridge
buildtool build -p modules/carla_cosim

# End-to-end planning
buildtool build -p modules/e2e --gpu
```

If the shell reports `buildtool: command not found`, run `aem enter` first. If it reports
a dependency version mismatch, run `buildtool upgrade` and build again.

## Step 6: Maps, profile, and DreamView+

Download the maps you need. `nuscenes_e2e` and the CARLA scenario use `carla_town10hd`;
the example and offline playback use `sunnyvale`:

```bash
buildtool map get carla_town10hd

# Optional: map for the example record
buildtool map get sunnyvale
```

If `carla_town10hd` is not in the available map list, copy `data/map_data/carla_town10hd`
from an existing workspace, or point `map_file` in `modules/carla_cosim/conf/common.pb.txt` to an
existing Town10HD map.

Select the vehicle profile. End-to-end planning normally uses `nuscenes_e2e`, while CARLA
lockstep uses `carla_mkz`:

```bash
aem profile use nuscenes_e2e
```

Start DreamView+:

```bash
aem bootstrap start --plus
```

Open `http://localhost:8888` in a browser and select the required mode. To play an offline
record, download it from **Resource Manager** in DreamView+, or download it from the command line:

```bash
wget https://apollo-system.cdn.bcebos.com/dataset/6.0_edu/demo_3.5.record \
  -P $HOME/.apollo/resources/records/
```

Select the record and its map in DreamView+, then click play. You can also play it directly
inside the container:

```bash
cyber_recorder play -f ~/.apollo/resources/records/demo_3.5.record -l
```

`-l` loops the record. Remove it when looping is not needed.

For CARLA co-simulation, prepare the CARLA image and startup script by following
[CARLA co-simulation installation](../应用实践/开发调试教程/CARLA联合仿真/Carla安装.md),
then start the corresponding DAG in this workspace.

## Step 7: Remove the workspace (optional)

```bash
# Remove the container from the workspace directory
aem remove

# Return to the parent directory and remove the workspace
cd ..
rm -r apollo-e2e
```

## Difference from the legacy source installation

| Legacy source installation | apollo-e2e package management |
| --- | --- |
| `docker/scripts/dev_start.sh` | `aem start` |
| `docker/scripts/dev_into.sh` | `aem enter` |
| `./apollo.sh build` | `buildtool build` |
| Manually managed dependencies | `buildtool` installs them from `cyberfile.xml` |

The legacy scripts are no longer recommended in Apollo 12. Replace commands found in older
documents according to this table.
