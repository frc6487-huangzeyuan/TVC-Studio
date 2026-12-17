#pragma once
#include <map>
#include <string>
#include <vector>
#include <cstring>
extern std::map<std::string,std::vector<uint8_t>> silPreferences;
class Preferences {
 std::string ns;
public:
 bool begin(const char* name,bool){ns=name;return true;}
 void end(){}
 bool isKey(const char*k){return silPreferences.count(ns+"/"+k)>0;}
 bool remove(const char*k){return silPreferences.erase(ns+"/"+k)>0;}
 size_t getBytesLength(const char*k){return silPreferences[ns+"/"+k].size();}
 size_t getBytes(const char*k,void*p,size_t n){auto&v=silPreferences[ns+"/"+k];size_t m=std::min(n,v.size());if(m)std::memcpy(p,v.data(),m);return m;}
 size_t putBytes(const char*k,const void*p,size_t n){auto*b=static_cast<const uint8_t*>(p);silPreferences[ns+"/"+k]={b,b+n};return n;}
 uint8_t getUChar(const char*k,uint8_t fallback){auto&v=silPreferences[ns+"/"+k];return v.empty()?fallback:v[0];}
 size_t putUChar(const char*k,uint8_t v){return putBytes(k,&v,1);}
};
