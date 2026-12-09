# Jetson access (local only, listed in .gitignore)

- Host: 100.69.101.29 (ubuntu.tail8cb33a.ts.net, over Tailscale)
- User: psi
- Login: ssh -i ~/.ssh/id_ed25519_jetson psi@100.69.101.29
- Password: ilovepsi 
- Start containers: cd ~/PSI-vtol-team/jetson && docker compose -f compose.jetson.yaml up -d
- Enter ROS 2 container: docker exec -it ros2-vision bash
