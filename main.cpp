#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <iostream>
#include "sbot_controller.h"

// MuJoCo objects
mjModel* m = nullptr;
mjData* d = nullptr;
mjvCamera cam;
mjvOption opt;
mjvScene scn;
mjrContext con;

// Controller
SBotController* controller = nullptr;

// GLFW window
GLFWwindow* window = nullptr;

// Mouse state
bool button_left = false;
bool button_middle = false;
bool button_right = false;
double lastx = 0, lasty = 0;

//------------------------------------------------------
// Keyboard callback
//------------------------------------------------------
void keyboard(GLFWwindow* window, int key, int scancode, int act, int mods) {
    if (act == GLFW_PRESS) {
        switch (key) {
            case GLFW_KEY_W:
                controller->driveForward(5.0);
                break;
            case GLFW_KEY_S:
                controller->stop();
                break;
            case GLFW_KEY_A:
                controller->turnLeft(3.0);
                break;
            case GLFW_KEY_D:
                controller->turnRight(3.0);
                break;
            case GLFW_KEY_ESCAPE:
                glfwSetWindowShouldClose(window, 1);
                break;
        }
    }
}

//------------------------------------------------------
// Mouse button callback
//------------------------------------------------------
void mouse_button(GLFWwindow* window, int button, int act, int mods) {
    // update button state
    button_left   = (button == GLFW_MOUSE_BUTTON_LEFT   && act == GLFW_PRESS) || (button_left   && act != GLFW_RELEASE);
    button_middle = (button == GLFW_MOUSE_BUTTON_MIDDLE && act == GLFW_PRESS) || (button_middle && act != GLFW_RELEASE);
    button_right  = (button == GLFW_MOUSE_BUTTON_RIGHT  && act == GLFW_PRESS) || (button_right  && act != GLFW_RELEASE);

    // update mouse position
    glfwGetCursorPos(window, &lastx, &lasty);
}

//------------------------------------------------------
// Mouse move callback
//------------------------------------------------------
void mouse_move(GLFWwindow* window, double xpos, double ypos) {
    if (!button_left && !button_middle && !button_right)
        return;

    // get current framebuffer
    mjrRect viewport = {0, 0, 0, 0};
    glfwGetFramebufferSize(window, &viewport.width, &viewport.height);

    // compute mouse displacement
    double dx = xpos - lastx;
    double dy = ypos - lasty;
    lastx = xpos;
    lasty = ypos;

    // determine action based on mouse buttons
    int action = (button_right ? mjMOUSE_MOVE_H : 0) +
                 (button_left  ? mjMOUSE_ROTATE_H : 0) +
                 (button_middle? mjMOUSE_ZOOM : 0);

    // apply mouse action
    mjv_moveCamera(m, action, dx / viewport.height, dy / viewport.height, &scn, &cam);
}

//------------------------------------------------------
// Scroll callback
//------------------------------------------------------
void scroll(GLFWwindow* window, double xoffset, double yoffset) {
    mjv_moveCamera(m, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &scn, &cam);
}

//------------------------------------------------------
// Main
//------------------------------------------------------
int main(int argc, char** argv) {
    // Init GLFW
    if (!glfwInit()) {
        std::cerr << "Could not initialize GLFW" << std::endl;
        return 1;
    }

    // Create window
    window = glfwCreateWindow(1200, 900, "SBot Simulation", NULL, NULL);
    if (!window) {
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);  // vsync

    // Callbacks
    glfwSetKeyCallback(window, keyboard);
    glfwSetMouseButtonCallback(window, mouse_button);
    glfwSetCursorPosCallback(window, mouse_move);
    glfwSetScrollCallback(window, scroll);

    // Load MuJoCo model
    char error[1000] = "Could not load XML model";
    m = mj_loadXML("/home/shaihan/Sbot_sim/SBot_description/sbot.xml", 0, error, 1000);
    if (!m) {
        std::cerr << error << std::endl;
        return 1;
    }

    // Make data
    d = mj_makeData(m);

    // Init controller
    controller = new SBotController(m, d);

    // Init visualization
    mjv_defaultCamera(&cam);
    mjv_defaultOption(&opt);
    mjv_defaultScene(&scn);
    mjr_defaultContext(&con);

    mjv_makeScene(m, &scn, 2000);
    mjr_makeContext(m, &con, mjFONTSCALE_150);

    // Camera setup
    cam.lookat[0] = 0;
    cam.lookat[1] = 0;
    cam.lookat[2] = 0.2;
    cam.distance = 1.5;
    cam.azimuth = 90;
    cam.elevation = -20;

    // Simulation loop
    while (!glfwWindowShouldClose(window)) {
        // Step physics
        mj_step(m, d);

        // Get viewport
        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);

        // Update scene
        mjv_updateScene(m, d, &opt, nullptr, &cam, mjCAT_ALL, &scn);

        // Render
        mjr_render(viewport, &scn, &con);

        // Swap and poll
        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    // Cleanup
    delete controller;
    mjv_freeScene(&scn);
    mjr_freeContext(&con);
    mj_deleteData(d);
    mj_deleteModel(m);
    glfwTerminate();

    return 0;
}
