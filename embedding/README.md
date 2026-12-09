# embedding

Firmware for the modules: `stm32/` (motor control), `esp32c3/` and `esp32c6/` (micro-ROS
over Wi-Fi, talks to the STM32 over UART), `espcam/` (camera board).

## Network (real robots)

```
ChulaWiFi ── Raspberry Pi (ARM-A76-1) ── eth0 ── ASUS RT-BE58 Go (access point only)
             192.168.10.1                          192.168.10.210
             router + DHCP for 192.168.10.0/24      Wi-Fi: MRR_5G  (laptops)
                                                           MRR_IoT (ESP32s)
```

- The Pi does the routing and DHCP. The ASUS only broadcasts Wi-Fi (AP mode), so router
  settings like DHCP reservations or static routes are on the Pi, not the ASUS.
- Both SSIDs are the same `192.168.10.0/24` network, so a laptop on MRR_5G reaches the
  ESP32s on MRR_IoT directly.
- Wi-Fi, router and Pi passwords are not in this repo. Ask the team.
- The hotspot setup in `ros2_ws/src/communcation/README.md` is no longer used.

## Where the ESP32s send to

Every ESP32 sends micro-ROS to **`192.168.10.5`, UDP port `8888`**, ROS domain **12**.
This is compiled into the firmware: it isn't discovered, and the agent can't change it.

- Set with `idf.py menuconfig`: `CONFIG_ESP_WIFI_SSID`, `CONFIG_ESP_WIFI_PASSWORD`,
  `CONFIG_MICRO_ROS_AGENT_IP`, `CONFIG_MICRO_ROS_AGENT_PORT`. The domain id is `ROS_DOMAIN_ID`
  in `main/main.c`.
- The `sdkconfig` actually flashed is **not committed**. `esp32c3/sdkconfig.idf6.1.bak` is old
  (`ASUS_28` / `192.168.50.200`); don't trust it.
- Namespace per module: `MODULE_NAMESPACE` in `main/robot_config.h` (`/module_0` ... `/module_3`).
- While waiting, an ESP32 tries the agent every 1 s. Without `/cmd_vel` for 500 ms its wheels
  stop, so the robots stand still when the agent or the PC goes away.

So **the agent must run on whichever machine has the IP `192.168.10.5`**, and only one machine
may have it at a time.

## Run the agent (Linux PC)

1. Connect to MRR_5G and give the PC the static IP `.5`:
   ```bash
   nmcli con modify MRR_5G ipv4.method manual ipv4.addresses 192.168.10.5/24 \
       ipv4.gateway 192.168.10.1 ipv4.dns 192.168.10.1
   nmcli con up MRR_5G
   ip -br addr show wlo1          # must show 192.168.10.5/24
   ```
2. Start the agent (Docker image `microros/micro-ros-agent:humble`; your user needs to be in the
   `docker` group):
   ```bash
   docker run -d --name uros_agent --net=host microros/micro-ros-agent:humble udp4 --port 8888
   ```
   `--net=host` is required; without it the container can't receive the ESP32 packets.
3. Check, within a few seconds:
   ```bash
   docker logs -f uros_agent | grep "session established"   # one line per module
   ros2 node list                                          # /module_0..3/esp32_module
   ros2 topic hz /module_0/esp32/vel_state                 # about 20 Hz
   ```
   The PC shell needs `ROS_DOMAIN_ID=12` and `ROS_LOCALHOST_ONLY=0`.

### Stop the agent and free the IP

```bash
docker rm -f uros_agent
nmcli con modify MRR_5G ipv4.method auto ipv4.addresses "" ipv4.gateway "" ipv4.dns ""
nmcli con up MRR_5G
```

## Moving the agent to another machine

1. The machine running it now stops its agent and frees `.5` (see above).
2. The new machine sets the static IP `192.168.10.5` (on Windows, in the Wi-Fi adapter's IPv4
   settings) and starts its agent.
3. The ESP32s move over within a few seconds. Nothing on the robots needs to change.

Other PCs can stay on MRR_5G with normal DHCP and still use every topic (`algo_node`, RViz,
teleop), because everything is on domain 12 across the network.

## Troubleshooting

- **Agent running but no ESP32 connects:** some other device probably holds `.5`. Run
  `ping 192.168.10.5` from a machine that isn't `.5`. Two machines with `.5` will both
  misbehave.
- **Duplicate `/module_i/esp32_module` nodes in `ros2 node list`:** this is a stale cache from
  reconnects or an agent that was killed, not real nodes. Fix it with
  `ros2 daemon stop && ros2 daemon start`.
- **Only one agent at a time.** Don't run a second one "to be safe".
- **Finding the ESP32s:** the Pi's DHCP leases in
  `/var/lib/NetworkManager/dnsmasq-eth0.leases` list them as MAC `14:63:93:...`. Their IPs can
  change; the agent IP can't.
- **Making it permanent:** reflash all ESP32s with a reserved IP, or reserve `.5` in the Pi's
  DHCP for the agent PC, so it no longer depends on who sets `.5` by hand.
