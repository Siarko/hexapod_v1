#include "vector3I.h"

Vector3I::Vector3I(int x, int y, int z){
    this->x = x;
    this->y = y;
    this->z = z;
}
Vector3I::Vector3I() : Vector3I(0,0,0){}