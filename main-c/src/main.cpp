#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <algorithm>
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
    {{-1.0f, 0.0f, -1.0f}, { 1.0f, 0.0f, -1.0f}, { 0.0f, 0.0f, 1.0f}}
};
TriangleMesh colormesh{
    {{1.0f, 1.0f, 1.0f}}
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
float lowestPoint(const PhysicsObject& object){
    float lowest = INFINITY;

    for(const Triangle& t : object.mesh){
        for(const glm::vec3& vertex : {t.a, t.b, t.c}){
            glm::vec3 worldVertex =object.orientation * vertex + object.position;

            lowest = std::min(worldVertex.z, lowest);
        }
    }

    return lowest;
}
void updateObject(PhysicsObject& object, float dt){
    const glm::vec3 velocity=object.velocity;
    const float c=0.5f*rho0*std::exp(-object.position.z/scaleHeight)*dragCoefficient;
    const float speed=glm::length(velocity);

    const glm::vec3 gravityAcceleration{0.0f, 0.0f, -gravity};
    const glm::vec3 dragAcceleration=-(c/object.mass)*speed*velocity*projectedTriangleArea(object, false);

    object.acceleration=gravityAcceleration + dragAcceleration;

    object.position+=velocity*dt;
    object.velocity+=object.acceleration*dt;
}



// OpenGL shader helpers.
GLuint compileShader(GLenum type, const char* source){ //from stack overflow
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    GLint success;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        char log[512];
        glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
        std::cerr << "Shader compilation failed:\n" << log << '\n';
        glDeleteShader(shader);
        return 0;
    }

    return shader;
}

GLuint createShaderProgram(){ //from stack overflow.
    const char* vertexSource = R"(
        #version 330 core
        layout (location = 0) in vec3 aPosition;
        uniform mat4 uMvp;

        void main()
        {
            gl_Position = uMvp * vec4(aPosition, 1.0);
        }
    )";

    const char* fragmentSource = R"(
        #version 330 core
        out vec4 FragColor;

        uniform vec3 uColor;

        void main()
        {
            FragColor = vec4(uColor, 1.0);
        }
    )";

    GLuint vertexShader = compileShader(GL_VERTEX_SHADER, vertexSource);
    GLuint fragmentShader = compileShader(GL_FRAGMENT_SHADER, fragmentSource);
    if (!vertexShader || !fragmentShader) {
        return 0;
    }

    GLuint program = glCreateProgram();
    glAttachShader(program, vertexShader);
    glAttachShader(program, fragmentShader);
    glLinkProgram(program);

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    GLint success;
    glGetProgramiv(program, GL_LINK_STATUS, &success);
    if (!success) {
        char log[512];
        glGetProgramInfoLog(program, sizeof(log), nullptr, log);
        std::cerr << "Shader linking failed:\n" << log << '\n';
        glDeleteProgram(program);
        return 0;
    }

    return program;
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


    const GLuint shaderProgram = createShaderProgram();
    if (!shaderProgram) {
        glfwDestroyWindow(window);
        glfwTerminate();
        return -1;
    }

    const float vertices[] = {
        -1.0f, 0.0f, -1.0f,
         1.0f, 0.0f, -1.0f,
         0.0f, 0.0f,  1.0f
    };

    GLuint vertexArray;
    GLuint vertexBuffer;

    glGenVertexArrays(1, &vertexArray); //for vao
    glGenBuffers(1, &vertexBuffer); //for vbo

    glBindVertexArray(vertexArray); //active
    glBindBuffer(GL_ARRAY_BUFFER, vertexBuffer);//activate
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);//to gpu.
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), nullptr);//for layout
    glEnableVertexAttribArray(0);//for layout
    glBindVertexArray(0);// unbind vao as done.

    PhysicsObject tri;
    tri.mass=10.0f;
    tri.position={0.0f, 0.0f, 8.0f};
    tri.velocity={0.0f, 0.0f, 0.0f};
    tri.acceleration={0.0f, 0.0f, -9.81f};

    tri.centerOfMass={0.0f, 0.2f, 0.0f};
    tri.orientation = glm::mat3(glm::rotate(
        glm::mat4(1.0f),
        glm::radians(45.0f),
        glm::vec3(1.0f, 0.0f, 0.0f)
        ));
    tri.angularVelocity = glm::vec3(0.0f);

    tri.mesh=mesh;

    const float aspectRatio=1280.0f/720.0f;
    const glm::mat4 projection=glm::perspective(glm::radians(45.0f),aspectRatio,0.1f,100.0f);
    const glm::mat4 view=glm::lookAt(glm::vec3(12.0f, -18.0f, 12.0f),glm::vec3(0.0f, 0.0f, 4.0f),glm::vec3(0.0f, 0.0f, 1.0f));//camerapos, camera looks at, upwards direction.


    const float groundZ = 0.0f;
    const float groundVertices[] = {
        -20.0f, -20.0f, groundZ,
        20.0f, -20.0f, groundZ,
        20.0f,  20.0f, groundZ,

        -20.0f, -20.0f, groundZ,
        20.0f,  20.0f, groundZ,
        -20.0f,  20.0f, groundZ
    };
    GLuint groundVao, groundVbo;
    glGenVertexArrays(1, &groundVao);
    glGenBuffers(1, &groundVbo);

    glBindVertexArray(groundVao);
    glBindBuffer(GL_ARRAY_BUFFER, groundVbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(groundVertices),groundVertices, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE,3*sizeof(float), nullptr);
    glEnableVertexAttribArray(0);
    glBindVertexArray(0);
    //get locations of variables, since universly declared. 
    const GLint mvpLocation=glGetUniformLocation(shaderProgram, "uMvp");
    const GLint colorLocation=glGetUniformLocation(shaderProgram, "uColor");
    double previousFrameTime = glfwGetTime();

    // Render and simulate until the user closes the window.
    while (!glfwWindowShouldClose(window)){
        const double currentFrameTime = glfwGetTime();
        const float deltaTime = static_cast<float>(std::min(currentFrameTime - previousFrameTime, 0.05));// chnge in time.

        previousFrameTime = currentFrameTime;

        updateObject(tri, deltaTime);
        float lowest=lowestPoint(tri);

        if(lowest<=groundZ){
            tri.position.z+=groundZ-lowest;

            if(tri.velocity.z<0.0f){
                tri.velocity.z=0.0f;
            }
        }

        int framebufferWidth;
        int framebufferHeight;
        glfwGetFramebufferSize(window, &framebufferWidth, &framebufferHeight);
        glViewport(0, 0, framebufferWidth, framebufferHeight);
        glClearColor(0.08f, 0.08f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);


        glUseProgram(shaderProgram);

        const glm::mat4 groundMvp=projection*view;
        glUniformMatrix4fv(mvpLocation, 1, GL_FALSE, glm::value_ptr(groundMvp));

        
        glUniform3f(colorLocation, 0.0f, 1.0f, 0.0f);


        glBindVertexArray(groundVao);
        glDrawArrays(GL_TRIANGLES, 0, 6);

        const glm::mat4 model=glm::translate(glm::mat4(1.0f), tri.position)*glm::mat4(tri.orientation);

        const glm::mat4 mvp=projection*view * model;
        glUniformMatrix4fv(mvpLocation, 1, GL_FALSE, glm::value_ptr(mvp));

        
        glUniform3f(colorLocation, 1.0f, 1.0f, 1.0f);
        glBindVertexArray(vertexArray);
        glDrawArrays(GL_TRIANGLES, 0, 3);

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    // Release the window and GLFW resources.
    glDeleteBuffers(1, &vertexBuffer);
    glDeleteVertexArrays(1, &vertexArray);
    glDeleteBuffers(1, &groundVbo);
    glDeleteVertexArrays(1, &groundVao);
    glDeleteProgram(shaderProgram);
    glfwDestroyWindow(window);
    glfwTerminate();
    // Return 0 to indicate successful program shutdown.
    return 0;
}
