from moveit.planning import MoveItPy


def fahre_zu(robot, arm, pose_name):
    arm.set_start_state_to_current_state()
    arm.set_goal_state(configuration_name=pose_name)   # <-- 1: Ziel kommt von aussen
    plan = arm.plan()
    if not plan:
        print(f"Planung zu {pose_name} fehlgeschlagen")
        return False
    robot.execute(plan.trajectory, controllers=[])
    print(f"{pose_name} erreicht")
    return True


def main():
    robot = MoveItPy(node_name="pick_place")
    arm = robot.get_planning_component("arm")          # <-- 2: Name wie in RViz

    for pose in ["home", "ready", "home"]:
        if not fahre_zu(robot, arm, pose):             # <-- 3: die 3 Dinge aus der def
            break


if __name__ == "__main__":
    main()