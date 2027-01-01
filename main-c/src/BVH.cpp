#include "BVH.h"
#include "BVH.h"

void AABB::expand(const glm::vec3& point){
    for(int i=0; i<3; i++){
        min[i]=glm::min(min[i], point[i]);
        max[i]=glm::max(max[i], point[i]);
    }
}

void AABB::expand(const AABB& other){
    for(int i=0; i<3; i++){
        min[i]=glm::min(min[i], other.min[i]);
        max[i]=glm::max(max[i], other.max[i]);
    }
}

bool AABB::intersects(const AABB& other) const{
    if(max[0]<other.min[0] || other.max[0]<min[0]){
        return false;
    }
    if(max[1]<other.min[1] || other.max[1]<min[1]){
        return false;
    }
    if(max[2]<other.min[2] || other.max[2]<min[2]){
        return false;
    }
    return true;
}

glm::vec3 AABB::center() const{
    return (max+min)/2.0f;
}

float AABB::surfaceArea() const{
    glm::vec3 extent=max-min;

    return 2.0f*(extent.x*extent.y+extent.x*extent.z+extent.y*extent.z);
}

AABB AABB::transform(const glm::mat3& orientation,const glm::vec3& position) const{
    ///
    //essentialy center'=orientation*center+pos. extent'=|orientation|*extent. 
    ///

    glm::vec3 c=center();
    glm::vec3 extent=(max-min)/2.0f;

    glm::vec3 worldCenter=orientation*c+position;

    glm::mat3 absOrientation{glm::abs(orientation[0]), glm::abs(orientation[1]), glm::abs(orientation[2])};

    glm::vec3 worldExtent=absOrientation*extent;

    AABB result;
    result.min=worldCenter-worldExtent;
    result.max=worldCenter+worldExtent;

    return result;
}

bool BVHNode::isLeaf() const{
    return triangleCount>0;
}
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