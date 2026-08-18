#ifndef __UTILS_H__
#define __UTILS_H__

#include <queue>
#include <algorithm>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <utility>


//16 bit
inline uint16_t UInt16Val2HostOrder(const void* ptr)
{
    auto char_ptr = reinterpret_cast<const char*>(ptr);
    return (((uint16_t(*char_ptr) << 8) & 0xFF00)
    | ((uint16_t(*(char_ptr + 1))) & 0x00FF));
}

inline int16_t Int16Val2HostOrder(const void* ptr)
{
    return int16_t(UInt16Val2HostOrder(ptr));
}

inline void UInt16Val2BigOrder(uint16_t val, void* ptr)
{
    auto char_ptr = reinterpret_cast<char*>(ptr);
    char_ptr[0] = char((val & 0xFF00) >> 8);
    char_ptr[1] = char(val & 0x00FF);
}

inline void Int16Val2BigOrder(int16_t val, void* ptr)
{
    UInt16Val2BigOrder(uint16_t(val), ptr);
}

// 32 bit
inline uint32_t UInt32Val2HostOrder(const void* ptr)
{
    auto char_ptr = reinterpret_cast<const char*>(ptr);
    return (((uint32_t(*char_ptr) << 24)   & 0xFF000000)
    | ((uint32_t(*(char_ptr + 1)) << 16) & 0x00FF0000)
    | ((uint32_t(*(char_ptr + 2)) << 8) & 0x0000FF00)
    | (uint32_t(*(char_ptr + 3)) & 0x000000FF));
}

inline int32_t Int32Val2HostOrder(const void* ptr)
{
    return int32_t(UInt32Val2HostOrder(ptr));
}


inline void UInt32Val2BigOrder(uint32_t val, void* ptr)
{
    auto char_ptr = reinterpret_cast<char*>(ptr);
    char_ptr[0] = char((val & 0xFF000000) >> 24);
    char_ptr[1] = char((val & 0x00FF0000) >> 16);
    char_ptr[2] = char((val & 0x0000FF00) >> 8);
    char_ptr[3] = char( val & 0x000000FF);
}

inline void Int32Val2BigOrder(int32_t val, void* ptr)
{
    UInt32Val2BigOrder(uint16_t(val), ptr);
}

// 64 bit
inline uint64_t UInt64Val2HostOrder(const void* ptr)
{
    auto char_ptr = reinterpret_cast<const char*>(ptr);
    return (((uint64_t(*char_ptr) << 56)   & 0xFF00000000000000)
    | ((uint64_t(*(char_ptr + 1)) << 48) & 0x00FF000000000000)
    | ((uint64_t(*(char_ptr + 2)) << 40) & 0x0000FF0000000000)
    | ((uint64_t(*(char_ptr + 3)) << 32) & 0x000000FF00000000)
    | ((uint64_t(*(char_ptr + 4)) << 24) & 0x00000000FF000000)
    | ((uint64_t(*(char_ptr + 5)) << 16) & 0x0000000000FF0000)
    | ((uint64_t(*(char_ptr + 6)) << 8) & 0x000000000000FF00)
    | ((uint64_t(*(char_ptr + 7))) & 0x00000000000000FF));
}

inline int64_t Int64Val2HostOrder(const void* ptr)
{
    return int64_t(UInt64Val2HostOrder(ptr));
}

inline void UInt64Val2BigOrder(uint64_t val, void* ptr)
{
    auto char_ptr = reinterpret_cast<char*>(ptr);
    char_ptr[0] = char((val & 0xFF00000000000000) >> 56);
    char_ptr[1] = char((val & 0x00FF000000000000) >> 48);
    char_ptr[2] = char((val & 0x0000FF0000000000) >> 40);
    char_ptr[3] = char((val & 0x000000FF00000000) >> 32);
    char_ptr[4] = char((val & 0x00000000FF000000) >> 24);
    char_ptr[5] = char((val & 0x0000000000FF0000) >> 16);
    char_ptr[6] = char((val & 0x000000000000FF00) >> 8);
    char_ptr[7] = char(val & 0x00000000000000FF);
}

inline void Int64Val2BigOrder(int64_t val, void* ptr)
{
    UInt64Val2BigOrder(uint64_t(val), ptr);
}


template<typename T>
class SynchronizedQueue
{
public:

    SynchronizedQueue () :
      queue_(), mutex_(), cond_(), request_to_end_(false), enqueue_data_(true)
    {
    }

    void enqueue (const T& data)
    {
            std::unique_lock<std::mutex> lock (mutex_);

            if (enqueue_data_)
            {
                queue_.push (data);
                cond_.notify_one ();
            }
    }

    void enqueue(T&& data)
    {
            std::unique_lock<std::mutex> lock(mutex_);

            if (enqueue_data_)
            {
                //queue_.push(std::move(data));
                queue_.push(std::forward<T>(data));
                cond_.notify_one();
            }
    }

    template <typename... _Args>
    void emplace(_Args&&... __args)
    {
            std::unique_lock<std::mutex> lock(mutex_);
            if (enqueue_data_)
            {
                queue_.emplace(std::forward<_Args>(__args)...);
                cond_.notify_one();
            }
    }

    bool dequeue(T& result, uint16_t time_out = 0)
    {
            std::unique_lock<std::mutex> lock(mutex_);

            if (time_out == 0)
            {
                while (queue_.empty())
                {
                        cond_.wait(lock);
                }
            }
            else
            {
                while (queue_.empty())
                {
                        if (cond_.wait_for(lock, std::chrono::milliseconds(time_out)) == std::cv_status::timeout)
                                return false;
                }
            }

            if (request_to_end_)
            {
                doEndActions();
                return false;
            }
            result = std::move(queue_.front());
            queue_.pop();
            return true;
    }

    bool tryDequeue (T& result)
    {
        std::unique_lock<std::mutex> lock (mutex_);

        if(queue_.empty ())
            return false;

        if (request_to_end_)
        {
            doEndActions ();
            return false;
        }

        result = std::move(queue_.front ());
        queue_.pop ();

        return true;
    }

    void stopQueue ()
    {
        std::unique_lock<std::mutex> lock (mutex_);
        request_to_end_ = true;
        cond_.notify_one ();
    }

    unsigned int size () const
    {
        std::unique_lock<std::mutex> lock (mutex_);
        return static_cast<unsigned int> (queue_.size ());
    }

    bool isEmpty () const
    {
        std::unique_lock<std::mutex> lock (mutex_);
        return (queue_.empty ());
    }

    void Clear()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        while(!queue_.empty())
        {
            queue_.pop();
        }
    }
private:
    void doEndActions ()
    {
        enqueue_data_ = false;

        while (!queue_.empty ())
        {
            queue_.pop ();
        }
    }

    std::queue<T> queue_;            // Use STL queue to store data
    mutable std::mutex mutex_;       // The mutex to synchronise on
    std::condition_variable cond_;   // The condition to wait for
    bool request_to_end_;
    bool enqueue_data_;
};

#endif //__UTILS_H__
