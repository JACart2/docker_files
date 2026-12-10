# JACart Docker Environment

Docker setup for running the JACart software stack using **ROS 2 Jazzy** on **Ubuntu 24.04**.

## Prerequisites
*   **OS**: Ubuntu 24.04 (Noble Numbat)
*   **Hardware**: x86_64 system with NVIDIA GPU (CUDA capable)

## Setup

### Part 1: Host Machine Setup (One-time Admin Task)
*Perform this only once when configuring a fresh machine.*

1.  Clone this repository.
2.  Run the host bootstrap script to install system dependencies (Docker, NVIDIA drivers, VS Code, etc.):
    ```bash
    ./setup_cart_host_ubuntu24.sh
    ```
3.  **Reboot** the machine if NVIDIA drivers were installed or updated.

### Part 2: User Account Setup
*Perform this for every user account that will use this software.*

1.  Clone this repository (if you haven't already).
2.  Clone the `ai_navigation` repository into `~/dev_ws`:
    ```bash
    mkdir -p ~/dev_ws/src
    cd ~/dev_ws/src
    git clone https://github.com/JACart2/ai-navigation.git
    ```
3.  Add your user to the docker group to run containers without `sudo`:
    ```bash
    sudo usermod -aG docker $USER
    newgrp docker
    ```

## Usage

### Production / Cart Run
To start the cart stack and frontend UI with anomaly logging and rosbridge, but without the LLM-backed anomaly detection service:

All launch scripts default to cart_name `james` and ros_domain_id `0` if no flag is specified.

```bash
./run.sh [cart_name] [ros_domain_id]
```
To opt into the full anomaly detection/LLM service as well:
```bash
ENABLE_ANOMALY_DETECTION=true ./run.sh
```
### Development

To start the containers in a detached state and attach an interactive terminal to the backend:

All launch scripts default to cart_name `james` and ros_domain_id `0` if no flag is specified.

**Backend Development**
```bash
./dev-run-backend.sh [cart_name] [ros_domain_id]
```
* **Backend**: Stalled (interactive terminal attached).
* **Frontend**: Runs normally (web UI accessible at `localhost:5173`).
* Mounts your local workspace (default: `$HOME/dev_ws`) to `/dev_ws`.
* Terminal starts in `/dev_ws` with all ROS environments sourced.

**Optional: Anomaly Detection & Bag Recorder UI Development**
This needs `./dev-run-backend.sh` to be started first. `cart_name` and `ros_domain_id` must match.
```bash
./dev-run-anomaly-detection.sh [cart_name] [ros_domain_id]
```
* See [`dev-run-anomaly-detection.sh`](https://github.com/JACart2/docker_files/blob/main/dev-run-anomaly-detection.sh) for execution modes (`ANOMALY_MODE`), environment overrides (`RECORDER_PORT`, `BAG_RECORD_TOPICS`, `ANOMALY_AUTOSTART`), and dashboard registration flags.

#### Cart Name & ROS Domain ID Overrides

All launch scripts above configure cart dashboard registration via `dashboard-api.sh` and accept `CART_NAME` and `ROS_DOMAIN_ID` either as positional arguments or environment variables:

* **Positional arguments:** `./run.sh mycart 7` (1st arg sets `CART_NAME`, 2nd arg sets `ROS_DOMAIN_ID`).


* **Environment variables:** `CART_NAME=mycart ROS_DOMAIN_ID=7 ./run.sh`.

## Utility Scripts
*   `setup_cart_host_ubuntu24.sh`: One-stop setup for a fresh Ubuntu 24.04 machine.
*   `velodyne-net-setup.sh`: Sets up a static IP for the Velodyne LIDAR subnet (default: 192.168.1.254/24) on a suitable ethernet interface and configures a persistent systemd service to apply this at boot.

    > **Warning:** This will make the selected ethernet port unavailable for internet access while configured for the Velodyne network.

    You can override the default interface and IP using the `IFACE` and `HOST_IP` environment variables:
    ```bash
    IFACE=enp0s31f6 HOST_IP=192.168.1.100/24 ./scripts/velodyne-net-setup.sh
    ```
    After running, the network configuration will persist across reboots.
*   `initialize_host.sh`: Configures host network headers for Velodyne (IP 192.168.1.254) and X11 display permissions. **Run automatically** by start scripts.
*   `compose.yaml`: Defines the `backend` (ROS 2) and `frontend` (Web UI) services running in host network mode.
*   `dockerTeardown.sh`: Forcefully stops running containers.
*   `student_auth_setup.sh`: Helper for students on shared machines to configure their Git identity and authenticate with GitHub for the session.

### VSCode Integration

Install the [VSCode Devcontainers Extension](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers). This will enable you to code inside the containers. If you create the containers (using `dev-run-backend.sh` or `dev-run.sh`) and open the remote explorer tab in VSCode you should see the frontend and backend containers. Here is what it looks like:

![devcontainers](https://github.com/user-attachments/assets/f1954457-1171-4320-a687-2cc7833905c9)

Once you open the container in vscode, opening a terminal (through VSCode) will also give you access to the development container.

## Useful Docker Commands
- `docker run -it <image> /bin/bash`                :    Launch an image with a bash terminal (Simple way to check file structure)
- `docker exec -it <container id> /bin/bash`        :    Open a bash terminal inside a running container
- `docker container ls -a`                          :    List all containers (regardless of status)
- `docker images`                                   :    List all image details
- `docker build -t <image_name> <dockerfile_path>`  :    Manually rebuild a container
- `docker start -ai <container id>`                 :    Manually start a container

## Manual Clean Up
- `docker rm <Container id or name>`  :  Remove specified container
- `docker rmi <Image id or name>`     :  Remove specified image
