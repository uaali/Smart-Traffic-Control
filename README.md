# Smart Traffic Control - Quick Start Guide

A C++ traffic intersection simulation with real-time visualization using SFML. This program simulates vehicle behavior at a traffic intersection with different vehicle types, traffic light control, and emergency vehicle priority.

---

## ⚡ Quick Start (TL;DR)

### Windows
```
build.bat
SmartTrafficControl.exe
```

### Linux/Mac
```
make
./SmartTrafficControl
```

---

## 📋 Prerequisites

### Windows Users
1. **SFML 3.1.0** - Graphics library for rendering
   - Download: https://www.sfml-dev.org/download/sfml/3.1.0/
   - Extract to `C:\SFML-3.1.0` (or update build.bat with your path)

2. **MinGW Compiler** (if not already installed)
   - Included with CodeBlocks IDE, or
   - Download standalone: https://www.mingw-w64.org/
   - Ensure `g++` is in your PATH

3. **Optional: Arial Font** (if text doesn't display)
   - Copy `C:\Windows\Fonts\arial.ttf` to the project folder

### Linux/Mac Users
```bash
# Ubuntu/Debian
sudo apt-get install libsfml-dev build-essential

# macOS (with Homebrew)
brew install sfml
```

---

## 🔨 Building the Project

### Option 1: Windows Batch (Easiest for Windows)
```bash
build.bat
```
Generates: `SmartTrafficControl.exe`

### Option 2: GNU Make (Linux/Mac or MinGW)
```bash
make              # Compile
make clean        # Remove build artifacts
```
Generates: `SmartTrafficControl` (Linux/Mac) or `SmartTrafficControl.exe` (Windows MinGW)

### Option 3: CMake (Cross-platform)
```bash
mkdir build
cd build
cmake ..
cmake --build .
```
Generates: `build/SmartTrafficControl` or `build/SmartTrafficControl.exe`

---

## ▶️ Running the Program

### Windows
```bash
SmartTrafficControl.exe
```

### Linux/Mac
```bash
./SmartTrafficControl
```

### Expected Output
- A window opens showing an intersection with roads and traffic lights
- Vehicles spawn randomly and queue at traffic lights
- Statistics panel displays in real-time

---

## 🎮 Controls

| Key | Action |
|-----|--------|
| **P** | Pause/Resume simulation |
| **A** | Add 5 random vehicles |
| **E** | Spawn emergency vehicle (high priority) |
| **T** | Run test scenario (many vehicles) |
| **Q** | Quit program |
| **ESC** | Close window |

---

## 📊 What to Expect

### Simulation Features
- **4 Vehicle Types**: Cars, Buses, Trucks, Emergency Vehicles
- **Traffic Light Control**: Intelligent light phases based on traffic demand
- **Queue Management**: Vehicles queue by direction (North, South, East, West)
- **Emergency Priority**: Ambulances/Police get green lights automatically
- **Real-time Stats**: FPS, vehicle count, accident count displayed
- **Collision Detection**: Prevents vehicles from overlapping

### Intersection Elements
- 4-way intersection with traffic lights
- Lane queues for each direction
- Vehicle visualization with ID labels
- Real-time statistics panel

---

## ❌ Troubleshooting

### Problem: "Cannot find SFML"
**Solution:**
1. Verify SFML is installed at `C:\SFML-3.1.0`
2. Edit `build.bat` or `CMakeLists.txt` and change the SFML path
3. Rebuild with `build.bat` or `make`

### Problem: "g++ command not found" (Windows)
**Solution:**
1. Install MinGW or CodeBlocks with MinGW
2. Add MinGW to PATH:
   - Right-click `This PC` → Properties → Environment Variables
   - Add `C:\Program Files\CodeBlocks\MinGW\bin` to PATH
3. Restart terminal and retry `build.bat`

### Problem: Text not displaying in window
**Solution:**
1. Copy `C:\Windows\Fonts\arial.ttf` to the project root folder
2. Restart the program

### Problem: Program crashes on startup
**Possible causes:**
- Missing SFML DLLs → Reinstall SFML and rebuild
- Missing arial.ttf → Copy font file (see above)
- SFML path wrong → Check build.bat configuration

---

## 📁 Project Structure

```
Smart Traffic Control/
├── src/                    # C++ source files
│   ├── main.cpp          # Program entry point
│   ├── Simulation.cpp    # Main simulation engine
│   ├── Intersection.cpp  # Traffic control logic
│   └── Vehicle.cpp       # Vehicle classes
│
├── include/              # C++ header files
│   ├── Simulation.h
│   ├── Intersection.h
│   └── Vehicle.h
│
├── build.bat            # Windows build script
├── Makefile             # Linux/Mac build script
├── CMakeLists.txt       # CMake configuration
└── README.md  # This file
```

---

## 🔧 Advanced: Customizing the Build

### Windows MinGW with specific SFML location
Edit `build.bat`:
```batch
set SFML=C:\path\to\your\SFML-3.1.0
build.bat
```

### Linux with custom SFML installation
Edit `Makefile`:
```make
SFML = /path/to/your/sfml
make
```

### CMake with custom SFML path
```bash
mkdir build && cd build
cmake .. -DSFML_DIR=/path/to/SFML/lib/cmake/SFML
cmake --build .
```

---

## 📝 Requirements Summary

| Component | Version | Required |
|-----------|---------|----------|
| SFML | 3.1.0+ | ✅ Yes |
| C++ Standard | C++17 | ✅ Yes |
| Compiler | g++/clang | ✅ Yes |
| MinGW (Windows) | Latest | ✅ Yes (Windows) |
| CMake | 3.10+ | ⚠️ Optional (for CMake builds) |
| Make | GNU Make | ⚠️ Optional (for Makefile builds) |

---

## 📚 Additional Resources

- SFML Documentation: https://www.sfml-dev.org/documentation/3.1.0/
- C++ Reference: https://cppreference.com
- Traffic Control Theory: Search "traffic light algorithms"

---

**Last Updated:** May 2026  
**Language:** C++17  
**Graphics Library:** SFML 3.1.0
