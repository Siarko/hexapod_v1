#ifndef VECTOR2F_H
#define VECTOR2F_H

class Vector2F{
    public:
        float x, y;
        
        Vector2F();
        Vector2F(float x, float y);
        Vector2F rotate(float theta);

};

#endif