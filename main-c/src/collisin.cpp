#include "Collision.h"

#include "Collision.h"

std::vector<Contact> checkGroundCollision(
    const PhysicsObject& object, float height){

    std::vector<Contact> contacts;

    if(object.bvh.nodes.empty()){
        return contacts;
    }

    checkGroundRecursive(object, 0, height, contacts);

    return contacts;
}

void checkGroundRecursive(const PhysicsObject& object, std::size_t index,float height, std::vector<Contact>& contacts){
    const BVHNode& curr=object.bvh.nodes[index];
    AABB node=curr.bounds.transform(object.orientation, object.position);
    AABB ground;
    if(node.min.z>height){
        return;
    }
    if(!curr.isLeaf()){
        checkGroundRecursive(object, curr.left, height, contacts);
        checkGroundRecursive(object, curr.right, height, contacts);
        return;
    }
    size_t last_index=curr.triangleCount+curr.firstTriangle;
    for(size_t i=curr.firstTriangle; i<last_index; i++){
        const Triangle& t=object.mesh[object.bvh.triangleIndices[i]];

        for(const glm::vec3& vertex : {t.a,t.b,t.c}){

            glm::vec3 worldVertex=object.localToWorld(vertex);
            if(worldVertex.z>height){
                continue;
            }
            bool duplicate=false;
            for(const Contact& contact : contacts){
                glm::vec3 diff=contact.contactPoint-worldVertex;
                if(glm::length(contact.contactPoint-diff)<1e-10f){
                    duplicate=true;
                    break;
                }
            }
            if(!duplicate){
                Contact contact;
                contact.contactPoint=worldVertex;
                contact.normal={0.0f,0.0f,1.0f};
                contact.depth=height-worldVertex.z;

                contacts.push_back(contact);
            }

        }

    }
    
}