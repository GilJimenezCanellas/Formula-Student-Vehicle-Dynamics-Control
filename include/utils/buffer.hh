#ifndef BUFFER_KIKE
#define BUFFER_KIKE

#include <deque>
#include <numeric>

// Buffer using std::deque to resolve the pop_front action more efficiently.

template <typename BuffType>
class Buffer : private std::deque<BuffType>{
private:

    BuffType defaultValue = 0.0;
    int maxSize;
    bool startFull = false;

public:
    Buffer(const int &size) : maxSize(size) {}
    
    Buffer(const int &size, const BuffType &v) 
    : maxSize(size), defaultValue(v), startFull(true){
        this->assign(maxSize,v);
    }

    /*Const Functions*/
    
    bool isEmpty() const { return this->empty();}

    bool isFull() const { return this->size() == maxSize;}

    BuffType getSum() const{
        return (BuffType)std::accumulate(this->begin(),this->end(),BuffType(0));
    }

    BuffType getAverage() const{
        if(isEmpty()) return 0;
        return getSum()/BuffType(this->size());
    }

    /*Non-Const Functions*/

    void addElement(const BuffType &element) {
        if (isFull()) this->pop_front(); 
        this->push_back(element);
    }

    void reset(){ 
        this->clear(); 
        if(startFull) this->assign(maxSize,defaultValue);
    }

};

#endif
