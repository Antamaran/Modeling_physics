#include "PhysicsObject.h"
#include <algorithm>
#include <cmath>

PhysicsObject::PhysicsObject(float mass, const TriangleMesh& mesh): mass(mass), mesh(mesh){
    centerOfMass = calculateCenterOfMass();
}

glm::vec3 PhysicsObject::calculateCenterOfMass() const {
    glm::vec3 temp_com{0.0f};
    float totalArea = 0.0f;
    for(const Triangle &t: mesh){
        glm::vec3 a=t.b-t.a;
        glm::vec3 b=t.c-t.a;
        float area=0.5f*glm::length(glm::cross(a,b));
        totalArea+=area;
        temp_com+=(t.a+t.b+t.c)*area/3.0f;
    }

    if(totalArea == 0.0f){
        return glm::vec3(0.0f);
    }

    return temp_com / totalArea;
}

float PhysicsObject::lowestPoint() const {
    float lowest = INFINITY;

    for(const Triangle& t : mesh){
        for(const glm::vec3& vertex : {t.a, t.b, t.c}){
            glm::vec3 worldVertex=orientation*(vertex-centerOfMass)+position;

            lowest = std::min(worldVertex.z, lowest);
        }
    }

    return lowest;

}
void PhysicsObject::updateObject(float dt) {
    const float c=0.5f*rho0*std::exp(-position.z/scaleHeight)*dragCoefficient;
    const float speed=glm::length(velocity);

    const glm::vec3 gravityAcceleration{0.0f, 0.0f, -gravity};
    const glm::vec3 dragAcceleration=-(c/mass)*speed*velocity*projectedTriangleArea(false);

    acceleration=gravityAcceleration + dragAcceleration;

    velocity+=acceleration*dt;
    position+=velocity*dt;
}
float PhysicsObject::projectedTriangleArea(bool isClosedConvexMesh) const{
    if (glm::length(velocity) < 1e-6f) {
        return 0.0f;
    }
    glm::vec3 direction=glm::normalize(velocity);
    float totalarea = 0.0f;

    for(const Triangle& triangle : mesh){
        glm::vec3 triArea=0.5f*glm::cross(triangle.b-triangle.a, triangle.c-triangle.a);
        triArea=orientation*triArea;
        totalarea+=std::abs(glm::dot(triArea, direction));
    }

    return isClosedConvexMesh? 0.5f * totalarea: totalarea;
}