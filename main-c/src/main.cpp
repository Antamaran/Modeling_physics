#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <cmath>
#include <vector>
#include <iostream>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
//CONSTANTS
const float gravity = 9.81f;
const float rho0 = 1.225f;              // Sea-level air density (kg/m^3)
const float scaleHeight = 8500.0f;      // Atmosphere scale height (m)
const float dragCoefficient = 2.0f;
//SIMULATION CONSTANT
const float simulationStep = 0.01f;
float accumulatedTime = 0.0f;
float max_time=100.0f;

struct Triangle {
    glm::vec3 a;
    glm::vec3 b;
    glm::vec3 c;
};

using TriangleMesh = std::vector<Triangle>;

struct PhysicsObject{ //TODO: decide, do class or do c struct. 
    float mass;
    glm::vec3 position;
    glm::vec3 velocity;
    glm::vec3 acceleration;

    glm::vec3 centerOfMass;
    glm::mat3 orientation;
    glm::vec3 angularVelocity{0.0f};

    TriangleMesh mesh;

};
TriangleMesh mesh{
    {{-1.0f, -1.0f, 0.0f}, { 1.0f, -1.0f, 0.0f}, { 1.0f,  1.0f, 0.0f}},
    {{-1.0f, -1.0f, 0.0f}, { 1.0f,  1.0f, 0.0f}, {-1.0f,  1.0f, 0.0f}}
};

float projectedTriangleArea(const PhysicsObject& object, bool isClosedConvexMesh){
    if (glm::length(object.velocity) < 1e-6f) {
        return 0.0f;
    }
    glm::vec3 direction=glm::normalize(object.velocity);
    float totalarea = 0.0f;

    for(Triangle triangle: object.mesh){
        glm::vec3 triArea=0.5f*glm::cross(triangle.b-triangle.a, triangle.c-triangle.a);
        triArea=object.orientation*triArea;
        totalarea+=std::abs(glm::dot(triArea, direction));
    }

    return isClosedConvexMesh? 0.5f * totalarea: totalarea;
}

void updateObject(PhysicsObject& object, float dt){
    const glm::vec3 velocity=object.velocity;
    const float c=0.5f*rho0*std::exp(-object.position.z/scaleHeight)*dragCoefficient;
    const float speed = glm::length(velocity);

    const glm::vec3 gravityAcceleration{0.0f, 0.0f, -gravity};
    const glm::vec3 dragAcceleration =-(c/object.mass)*speed*velocity*projectedTriangleArea(object, false);

    object.acceleration = gravityAcceleration + dragAcceleration;

    object.position += velocity * dt;
    object.velocity += object.acceleration * dt;
}






int main(){
    // Initialize GLFW, which is operating system and window accses
    if (!glfwInit()){
        return -1;
    }

    // Request an OpenGL 3.3 context.
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);

    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    // Create a window that is 1280 by 720 pixels.
    // nullptr for fullscreen monitor; nullptr for no shared context.
    GLFWwindow* window = glfwCreateWindow(1280, 720,"Physics Simulation",nullptr,nullptr);

    // Stop cleanly if GLFW could not create the window or OpenGL context.
    if (!window){
        glfwTerminate();
        return -1;
    }

    // Make this window's OpenGL context active for the current thread.
    glfwMakeContextCurrent(window);

    // Load OpenGL function pointers supported by the graphics card.
    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress))){
        std::cerr << "Could not initialize GLAD\n";
        return -1;
    }

    // Enable the depth test so closer objects hide farther objects.
    glEnable(GL_DEPTH_TEST);


    //our object mesh

    PhysicsObject tri;
    tri.mass=10.0f;
    tri.position={0.0f, 0.0f, 1000.0f};
    tri.velocity={0.0f, 0.0f, 0.0f};
    tri.acceleration={0.0f, 0.0f, -9.81f};

    tri.centerOfMass={0.0f, 0.2f, 0.0f};
    tri.orientation={1.0f};
    tri.angularVelocity={0.0f};

    tri.mesh=mesh;

    // Render until the user closes the window.
    while (!glfwWindowShouldClose(window) && accumulatedTime<=max_time){
        updateObject(tri, simulationStep);
        accumulatedTime += simulationStep;
        glfwPollEvents();
    }

    // Release the window and GLFW resources.
    glfwDestroyWindow(window);
    glfwTerminate();
    // Return 0 to indicate successful program shutdown.
    return 0;
}
