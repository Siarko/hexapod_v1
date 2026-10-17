#include "vector3F.h"

Vector3F::Vector3F(float x, float y, float z){
    this->x = x;
    this->y = y;
    this->z = z;
}
Vector3F::Vector3F(int x, int y, int z) : Vector3F((float)x,(float)y,(float)z){}
Vector3F::Vector3F() : Vector3F(0,0,0){}