# Cafe Butler Robot 🤖
**Goat Robotics - ROS Developer Intern Assessment**

A ROS2 Humble + Nav2 autonomous butler robot for a café, handling 7 delivery scenarios.

---

## Architecture
Order Interface (CLI)

│

▼

/butler/order ──────────────────┐

/butler/confirm                 │

/butler/cancel                  │

▼

Butler Node (State Machine)

┌─────────────────────────┐

│ IDLE                     │

│ GOING_TO_KITCHEN         │

│ WAITING_KITCHEN          │

│ GOING_TO_TABLE           │

│ WAITING_TABLE            │

│ RETURNING_HOME           │

└──────────┬───────────────┘

│

▼

Nav2 (navigate_to_pose)

│

▼

TurtleBot3 in Gazebo

## World Layout
     [Table1]
        │
[Table2]──[HOME]──[Kitchen]

│

[Table3]

## 7 Scenarios Handled

| # | Scenario | Behavior |
|---|----------|----------|
| 1 | Single order, no confirmation needed | Home→Kitchen→Table→Home |
| 2 | No one attends (timeout anywhere) | Returns home after timeout |
| 3a | No kitchen confirmation | Kitchen timeout → Home |
| 3b | Kitchen confirmed, no table confirm | Table timeout → Kitchen → Home |
| 4 | Order cancelled mid-delivery | Cancel going to table → Kitchen → Home |
| 5 | Multiple orders | Home→Kitchen→Table1→Table2→Table3→Home |
| 6 | Multiple orders, table1 timeout | Skip table1 → table2,3 → Kitchen → Home |
| 7 | Multiple orders, table2 cancelled | Skip table2 → table1,3 → Kitchen → Home |

## Setup & Run

### 1. Install dependencies
```bash
sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-turtlebot3 ros-humble-turtlebot3-gazebo \
  ros-humble-turtlebot3-navigation2
```

### 2. Build
```bash
cd ~/goat_ws
colcon build --packages-select cafe_butler
source install/setup.bash
```

### 3. Generate map (first time only)
```bash
# Terminal 1
ros2 launch cafe_butler slam.launch.py

# Terminal 2 - drive robot around to map the cafe
ros2 run turtlebot3_teleop teleop_keyboard

# Terminal 3 - save map
ros2 run nav2_map_server map_saver_cli -f ~/goat_ws/src/cafe_butler/maps/cafe_map
```

### 4. Run butler
```bash
# Terminal 1
ros2 launch cafe_butler cafe_butler.launch.py

# Terminal 2
ros2 run cafe_butler order_interface
```

### 5. Test scenarios
Scenario 1

order table1

Scenario 5 (multiple)

order table1,table2,table3

Scenario 7 (cancel table2)

order table1,table2,table3

cancel table2

Send confirmation

confirm


## Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/butler/order` | String | Send order (e.g. "table1,table2") |
| `/butler/confirm` | String | Send confirmation |
| `/butler/cancel` | String | Cancel a table |
| `/butler/status` | String | Robot current status |

## Author
Abhay | Goat Robotics Assessment 2026
