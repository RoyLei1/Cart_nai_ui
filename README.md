# Cart Navigation UI

## 1. Start the live dashboard on the Jetson

Run the live dashboard from `~/Auto_Cart/ui` with the commissioned cart stack. It loads the ROS configuration and control code from the neighboring `ros/` directory.

For a fresh installation, set up the Python environment once.

```bash
source /opt/ros/jazzy/setup.bash &&
  cd "$HOME/Auto_Cart/ui" &&
  python3 -m venv --system-site-packages .venv &&
  .venv/bin/python -m pip install -r requirements.txt
```

With the cart stack running, start the dashboard.

```bash
cd "$HOME/Auto_Cart" && bash ui/run_live.sh
```

Open `http://127.0.0.1:18080` on the Jetson. For access from a Mac, run this on the Mac with the assigned username and current Jetson IP, then open the same address.

```bash
JETSON_USER='your-jetson-username'
JETSON_IP='your-jetson-ip'
ssh -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:18080:127.0.0.1:18080 "$JETSON_USER@$JETSON_IP"
```

## 2. Verify the dashboard

1. Check the current map, cart position, heading, speed, and sensor and button feedback. Button mappings come from the site's `cart_health.local.json`.
2. **Start exploration**, **Go to A**, and **Go to B** can move the cart. Use these controls only with an authorized operator. Use the physical E-stop in an emergency and verify the cart stops.
3. For live battery readings, run the battery data source separately. Start the dashboard with `bash ui/run_live.sh --battery-file "$HOME/cart-battery.json"` from `~/Auto_Cart`, or with `--battery-topic` and the site's actual ROS battery topic. Check that the readings update. Run the BLE examples from `~/Auto_Cart/ui`. [BLE setup](LIVE_READONLY.md#3-自动电池遥测)

## 3. Run the laptop simulator

From the root of this repository, run the simulation and open `http://127.0.0.1:8080`.

```bash
python3 -m venv .venv &&
  .venv/bin/python -m pip install -r requirements.txt &&
  .venv/bin/python app.py --mode sim
```
