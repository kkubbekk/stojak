#pragma once
#include "shared_data.hpp"
 

//tylko send data bo nasze metodki glownie dzialaja na callbackach
class band_communication
{
    protected:

    SharedNavigationData & shared_data_;

    public:

    band_communication(SharedNavigationData& shared_data) : shared_data_(shared_data)
    {
        
    }

    virtual ~band_communication() = default;

    virtual void send_to_band() = 0;

    

    





};