#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <functional>
#include <string>
#include <unordered_map>
#include <iostream>
#include <cmath>

namespace Geometry{


enum Direction {
    RIGHT, // 0
    DOWN, // 1
    
    LEFT, // 2 
    UP, // 3
}; // End of OrientationType

class Point_2d ;
class Box ;
inline Point_2d& get_up_left_point_2d(Point_2d& pt1, Point_2d& pt2) ;
inline const Point_2d& get_up_left_point_2d(const Point_2d& pt1, const Point_2d& pt2) ; 
inline Point_2d move_to(const Point_2d& pt, Direction dir) ; 
inline bool is_horizontal(Direction dir) ;

class Point_2d {
    protected:
        int _x;
        int _y;
    public:
        friend Geometry::Box ; 
        friend inline Point_2d Geometry::move_to(const Point_2d& pt, Direction dir) ;

        Point_2d(int _x = 0, int _y = 0): _x(_x), _y(_y) {}


        static const std::array<Point_2d, 4>& unit_directions_2d() {
            static const std::array<Point_2d, 4> arr { { { 1, 0}, { -1, 0}, { 0, -1}, { 0, 1} } };
            return arr; //LEFT,RIGHT,UP,DOWN
        }

        static Point_2d unit_directions_2d(Direction dir) {
            switch (dir){
                case RIGHT : return {1, 0} ;
                case LEFT : return {-1, 0} ;
                case DOWN : return {0, 1} ;
                case UP : return {0, -1} ;
            }
            throw std::logic_error("FRONT/BACK direction in 2d function.") ;
        }

        bool operator==(const Point_2d& rhs) const {
            return  (_x == rhs._x && _y == rhs._y);
        }

        bool eq_2d(const Point_2d& rhs) const {
            return (_x == rhs._x && _y == rhs._y);
        }


        bool neq_2d(const Point_2d& rhs) const {
            return (_x != rhs._x || _y != rhs._y);
        }


        void set(int nx, int ny) {
            _x = nx ; _y = ny ; 
        }

        void set(const Point_2d& rhs) {
            _x = rhs._x ; _y = rhs._y ;
        }

        int x() const {
            return _x ; 
        }

        int y() const {
            return _y ; 
        }

        bool operator<(const Point_2d& rhs) const {
            return  _x < rhs._x ||
                    _x == rhs._x && _y < rhs._y ;
        }

        Point_2d operator + (const Point_2d& rhs) const {
            return Point_2d(_x + rhs._x, _y + rhs._y) ;
        }
        
        Point_2d operator - (const Point_2d& rhs) const {
            return Point_2d(_x - rhs._x, _y - rhs._y);
        }

        void move_to(Direction& dir){
            if(dir==LEFT) -- _x ;
            else if(dir==RIGHT) ++ _x ;
            else if(dir==DOWN) ++ _y ;
            else if(dir==UP) -- _y ;
            throw std::logic_error("Unknown direction.") ;
        }

        Point_2d get_unit() const {
            int x = _x ? _x/abs(_x) : 0 ; 
            int y = _y ? _y/abs(_y) : 0 ; 
            return Point_2d(x, y);
        }

        bool is_aligned_2d(const Point_2d& rhs) const {
            return _x == rhs._x || _y == rhs._y ;
        }

        std::string to_string() const {
            return "(" + std::to_string(_x) + "," + std::to_string(_y) + ")" ;
        }

        friend std::ostream& operator<<(std::ostream& os, const Point_2d& pt) {
            os << "(" << pt._x << "," << pt._y << ")" ;
            return os ;
        }
}; // class Point_2d

class Box {
private:
    Point_2d _upLeft;
    Point_2d _downRight;
public:
    Box(int x1, int y1, int x2, int y2) : _upLeft({std::min(x1, x2), std::min(y1, y2)}), _downRight({std::max(x1, x2), std::max(y1, y2)}) {}
    Box(const Point_2d& pt1 = {0, 0}, const Point_2d& pt2 = {0, 0}) : Box(pt1.x(), pt1.y(), pt2.x(), pt2.y()) {}
    
    const Point_2d& upLeft() const {
        return _upLeft ;
    }

    const Point_2d& downRight() const {
        return _downRight ;
    }

    void set(const Point_2d& new_upLeft, const Point_2d& new_downRight) {
        _upLeft = new_upLeft ;
        _downRight = new_downRight ;
    }

    bool contain(const Point_2d& rhs) const {
        return (_upLeft._x <= rhs._x && rhs._x <= _downRight._x && _upLeft._y <= rhs._y && rhs._y <= _downRight._y);
    }

    bool contain(const Box& rhs) const {
        return (_upLeft._x <= rhs._upLeft._x && rhs._downRight._x <= _downRight._x && _upLeft._y <= rhs._upLeft._y && rhs._downRight._y <= _downRight._y);
    }

    void expand(int lx, int uy, int rx, int by){
        _upLeft._x -= lx ; _upLeft._y -= uy ; 
        _downRight._x += rx ; _downRight._y += by ; 
    }

    void expand(int x, int y) {
        _upLeft._x -= x ; _upLeft._y -= y ; 
        _downRight._x += x ; _downRight._y += y ; 
    }

    void expand(int v) {
        _upLeft._x -= v ; _upLeft._y -= v; 
        _downRight._x += v ; _downRight._y += v ; 
    }

    void expand_ratio(double hor_ratio, double ver_ratio) {
        double dx = _downRight._x - _upLeft._x + 1 ;
        double dy = _downRight._y - _upLeft._y + 1 ;
        int rx = std::max(0, int(std::floor(dx*(hor_ratio-1.0)/2))) ;
        int ry = std::max(0, int(std::floor(dy*(ver_ratio-1.0)/2))) ;

        if(hor_ratio > 1.0) rx = std::max(rx, 1) ;
        if(ver_ratio > 1.0) ry = std::max(ry, 1) ;
        expand(rx, ry) ;
    }

    void clip(Box& rhs) const {
        rhs._upLeft._x = std::max(_upLeft._x, rhs._upLeft._x);
        rhs._upLeft._y = std::max(_upLeft._y, rhs._upLeft._y);
        rhs._downRight._x = std::min(_downRight._x, rhs._downRight._x);
        rhs._downRight._y = std::min(_downRight._y, rhs._downRight._y);
    }

    int area() const {
        return (_downRight.x()-_upLeft.x()+1) * (_downRight.y()-_upLeft.y()+1) ;
    }

    bool is_valid_walk(const Point_2d& pt, Direction dir) const {
        return contain(pt + Point_2d::unit_directions_2d(dir))  ; 
    }

    std::string to_string() const {
        return "[" + _upLeft.to_string() + "," + _downRight.to_string() + "]" ;
    }

    friend std::ostream& operator<<(std::ostream& os, const Box& box) {
        os << "[" << box._upLeft << "," << box._downRight << "]" ;
        return os ;
    }
}; // class Box


inline
Direction get_direction_2d(const Point_2d& from, const Point_2d& to) {
    if (from.x() < to.x()) return RIGHT;
    else if (from.x() > to.x()) return LEFT;
    else if (from.y() < to.y()) return DOWN ;
    else if (from.y() > to.y()) return UP ;
    else  throw std::logic_error("Invalid move step (2D).\n");
}

inline
Point_2d& get_up_left_point_2d(Point_2d& pt1, Point_2d& pt2) {
    if(pt1.x() < pt2.x()) return pt1 ; 
    else if(pt1.x() > pt2.x()) return pt2 ; 
    else if(pt1.y() < pt2.y()) return pt1 ; 
    else if(pt1.y() > pt2.y()) return pt2 ; 
    throw std::logic_error("Same point comparasion.") ; 
}

inline
const Point_2d& get_up_left_point_2d(const Point_2d& pt1, const Point_2d& pt2) {
    if(pt1.x() < pt2.x()) return pt1 ; 
    else if(pt1.x() > pt2.x()) return pt2 ; 
    else if(pt1.y() < pt2.y()) return pt1 ; 
    else if(pt1.y() > pt2.y()) return pt2 ; 
    throw std::logic_error("Same point comparasion.") ; 
}

inline
Point_2d move_to(const Point_2d& pt, Direction dir){
    if(dir==LEFT) return Point_2d(pt._x-1, pt._y) ; 
    else if(dir==RIGHT)return Point_2d(pt._x+1, pt._y) ; 
    else if(dir==DOWN) return Point_2d(pt._x, pt._y+1) ; 
    else if(dir==UP) return Point_2d(pt._x, pt._y-1) ; 
    throw std::logic_error("Unknown direction.") ;
}

inline 
Direction reversed_direction(Direction dir){
    if(dir==LEFT) return RIGHT ;
    else if(dir==RIGHT)return LEFT ;
    else if(dir==DOWN) return UP ;
    else if(dir==UP) return DOWN ;
    throw std::logic_error("Unknown direction.") ;
}

inline 
bool is_horizontal(Direction dir) {
    return dir==LEFT || dir==RIGHT ;
}

} // namespace Geometry  


