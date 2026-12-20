#include "AABB.h"

void BVH::build(const TriangleMesh& mesh){
    nodes.clear();
    triangleIndices.clear();

    if(mesh.size()==0){
        return;
    }

    //allocate memory
    nodes.reserve(2*mesh.size()-1);
    triangleIndices.resize(mesh.size());

    for(int i=0; i<mesh.size(); i++){
        triangleIndices[i]=i;
    }

    buildRecursive(mesh, 0, mesh.size());
}
glm::vec3 Triangle::centroid() const{ //maybe store this when initialized, as to save time for computation later.
    return (a+b+c)/3.0f;
}

int BVH::buildRecursive(const TriangleMesh& mesh,int start, int end){
    BVHNode node;
    AABB bounds;
    AABB centroidBounds;
    
    int size=end-start;
    for(int i=start; i<end; i++){
        const Triangle& t=mesh[triangleIndices[i]];
        for(const glm::vec3& vertex : {t.a,t.b,t.c}){
            bounds.min=glm::min(bounds.min,vertex);
            bounds.max=glm::max(bounds.max,vertex);
        }
        centroidBounds.min=glm::min(centroidBounds.min,t.centroid());
        centroidBounds.max=glm::max(centroidBounds.max,t.centroid());
    }

    node.bounds=bounds;
    int nodeIndex=nodes.size();
    nodes.push_back(node);

    if(size<=4){
        nodes[nodeIndex].triangleCount=size;
        nodes[nodeIndex].firstTriangle=start;
        return nodeIndex;
    }

    glm::vec3 extent=centroidBounds.max-centroidBounds.min;
    int axis=0;

    if(extent.y>extent[axis]){
        axis=1;
    }

    if(extent.z>extent[axis]){
        axis=2;
    }

    int index=start;
    float pivot=centroidBounds.min[axis]+extent[axis]/2;
    for(int i=start; i<end; i++){
        if(mesh[triangleIndices[i]].centroid()[axis]<pivot){
            int temp=triangleIndices[i];
            triangleIndices[i]=triangleIndices[index];
            triangleIndices[index]=temp;
            index++;
        }   
    }

    if(index==start || index==end){
        index=start+size/2;
    }

    int left=buildRecursive(mesh, start, index);
    int right=buildRecursive(mesh, index, end);

    nodes[nodeIndex].left=left;
    nodes[nodeIndex].right=right;

    return nodeIndex;
}