import sys, os

from pathlib import Path
import shutil

skip_packages = ["mpc-planner-solver-generator", "docs"]


# 按目录和版本后缀构造 CMakeLists 和 package.xml 路径，并提示缺失的文件。
# 返回一对值，分别为两个候选是否都存在，以及按构建文件、包清单排序的路径列表。
def get_files(folder, ros_version: str):
    cmake_file = Path(os.path.join(folder, f"CMakeLists{ros_version}.txt"))
    package_file = Path(os.path.join(folder, f"package{ros_version}.xml"))

    exists = True
    if not cmake_file.is_file():
        print(f"CMakeLists{ros_version}.txt does not exist in {folder}")
        exists = False

    if not package_file.is_file():
        print(f"package{ros_version}.xml does not exist in {folder}")
        exists = False

    return exists, [cmake_file, package_file]


# 读取指定 CMake 文件内容，用 catkin_package 或 ament_cmake 特征识别 ROS1 或 ROS2。两个特征都未匹配时抛出 IOError。
def get_ros_mode(file_name) -> int:
    # Check if it is in ROS1 or ROS2 mode currently
    print(file_name)
    with open(file_name, "r") as file:
        content = file.read()
        if "catkin_package" in content:
            return 1
        elif "find_package(ament_cmake REQUIRED)" in content:
            return 2
        else:
            raise IOError(f"{file_name} is not in ROS1 or ROS2 mode")


# 读取唯一的 ROS 版本参数，比较当前生效的构建文件。模式不同才把原生效文件归档到相应版本后缀，再复制目标模板到生效路径。
# 这个脚本会改动所在目录的构建文件和包清单，因此通过检查模式决定是否做切换。
def main():
    # Check if the correct number of command line arguments is provided
    if len(sys.argv) != 2:
        print("Usage: python switch_to_ros.py <ROS_VERSION>")
        return

    # Access the command line argument
    ros_version = int(sys.argv[1])

    assert ros_version == 1 or ros_version == 2, "ROS version must be 1 or 2"

    print("ROS", ros_version)
    subfolders = [sys.path[0]]

    exist, check_files = get_files(subfolders[0], "")
    if not exist:
        cur_ros_mode = 0
    else:
        cur_ros_mode = get_ros_mode(check_files[0])

    if ros_version == cur_ros_mode:
        print(f"Already in ROS{ros_version} mode")
        return

    for folder in subfolders:

        exists, current = get_files(folder, "")
        exists1, ROS1 = get_files(folder, "1")
        exists2, ROS2 = get_files(folder, "2")

        if ros_version == 1:
            if not exists1:
                IOError(f"ROS files for ROS1 do not exist in {folder}")

            print(f"Switching to ROS1")
            if cur_ros_mode != 0:
                # Move the current ROS2 files to the version with a 2
                for i in range(len(ROS2)):
                    print(current[i])
                    print(ROS2[i])
                    os.rename(current[i], ROS2[i])

            # Now move the ROS1 files to the current
            for i in range(len(ROS1)):
                print(ROS1[i])
                print(current[i])
                shutil.copyfile(ROS1[i], current[i])

        elif ros_version == 2:
            if not exists2:
                IOError(f"ROS files for ROS2 do not exist in {folder}")

            print(f"Switching to ROS2")
            if cur_ros_mode != 0:
                # Move the current ROS1 files to the version with a 1
                for i in range(len(ROS1)):
                    print(current[i])
                    print(ROS1[i])
                    os.rename(current[i], ROS1[i])

            # Now move the ROS2 files to the current
            for i in range(len(ROS2)):
                print(ROS2[i])
                print(current[i])
                shutil.copyfile(ROS2[i], current[i])

            # for file in ROS2:
            #     os.remove(file)
            # for file in current:
            #     os.rename(file, file.with_name(file.name.split('.')[0]))


if __name__ == "__main__":
    main()
