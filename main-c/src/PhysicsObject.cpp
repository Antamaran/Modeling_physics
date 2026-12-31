#include "PhysicsObject.h"
#include <algorithm>
#include <cmath>
#include <glm/gtc/matrix_transform.hpp>

PhysicsObject::PhysicsObject(float mass, const TriangleMesh& amesh): mass(mass), mesh(amesh){

    glm::vec3 centerOfMass = calculateCenterOfMass();

    for(Triangle& t : mesh){
        t.a-=centerOfMass;
        t.b-=centerOfMass;
        t.c-=centerOfMass;
    }
    bvh.build(this->mesh);
}
AABB PhysicsObject::getWorldBounds() const{
    if(bvh.nodes.empty()){
        return AABB{};
    }
    return bvh.nodes[0].bounds.transform(orientation, position);
}

glm::vec3 PhysicsObject::localToWorld(const glm::vec3& point) const{
    return orientation*point+position;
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
            glm::vec3 worldVertex=orientation*(vertex)+position;

            lowest = std::min(worldVertex.z, lowest);
        }
    }

    return lowest;

}
void PhysicsObject::updateObject(float dt) {
    const float c=0.5f*rho0*std::exp(-position.z/scaleHeight)*dragCoefficient;

    glm::vec3 wind{5.0f, 0.0f,0.0f};//m/s CONSTANT
    for(const Triangle& t: mesh){

    }
    const glm::vec3 relativeVelocity=velocity-wind;
    const float speed=glm::length(relativeVelocity);

    const glm::vec3 gravityAcceleration{0.0f, 0.0f, -gravity};
    const glm::vec3 dragAcceleration=-(c/mass)*speed*velocity*projectedTriangleArea(false, velocity);

    acceleration=gravityAcceleration+dragAcceleration;
    velocity+=acceleration*dt;
    position+=velocity*dt;
    
    float angularSpeed=glm::length(angularVelocity);

    if(angularSpeed>1e-6f){
        float radians_rotated=(angularSpeed*dt);
        glm::vec3 axis=glm::normalize(angularVelocity);
        glm::mat3 rotation = glm::mat3(glm::rotate(glm::mat4(1.0f), radians_rotated, axis));
        orientation=orientation*rotation;
    }
}

float PhysicsObject::projectedTriangleArea(bool isClosedConvexMesh, glm::vec3 direction) const{
    if (glm::length(velocity) < 1e-6f) {
        return 0.0f;
    }
    float totalarea = 0.0f;

    for(const Triangle& triangle : mesh){
        glm::vec3 triArea=0.5f*glm::cross(triangle.b-triangle.a, triangle.c-triangle.a);
        triArea=orientation*triArea;
        totalarea+=std::abs(glm::dot(triArea, direction));
    }

    return isClosedConvexMesh? 0.5f * totalarea: totalarea;
}