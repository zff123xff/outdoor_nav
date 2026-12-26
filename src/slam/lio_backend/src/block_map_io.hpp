#pragma once
#include "voxel_block.hpp"
#include <filesystem>
#include <fstream>
#include <sstream>
#include <cstring>
#include <limits>
#include <vector>

namespace incremental_map {
// Stream uncompressed PCD. PCL binary_compressed has a field-major compressed
// payload and cannot be imported through this bounded reader; convert a copy first.
template<class Visitor>
size_t import_pcd(const std::filesystem::path &path,Visitor visit) {
  std::ifstream in(path,std::ios::binary);
  if(!in)throw std::runtime_error("cannot open prior PCD");
  std::map<std::string,std::vector<std::string>> header;
  std::string line,mode;
  for(size_t bytes=0;;){
    if(!std::getline(in,line)||line.size()>8192||(bytes+=line.size()+1)>65536)
      throw std::runtime_error("invalid PCD header");
    std::istringstream row(line);std::string key,value;
    if(!(row>>key)||key[0]=='#')continue;
    std::vector<std::string> values;while(row>>value)values.push_back(value);
    if(!header.emplace(key,values).second)throw std::runtime_error("duplicate PCD header field");
    if(key=="DATA"){if(values.size()!=1)throw std::runtime_error("invalid PCD DATA");mode=values[0];break;}
  }
  if(mode!="ascii"&&mode!="binary")throw std::runtime_error("incremental mapping requires ASCII or binary PCD; convert compressed PCD first");
  auto integer=[](const std::string &s){
    if(s.empty()||s[0]=='-')throw std::runtime_error("invalid PCD integer");
    size_t used=0;auto n=std::stoull(s,&used);if(used!=s.size())throw std::runtime_error("invalid PCD integer");return n;
  };
  const auto &fields=header.at("FIELDS"),&sizes=header.at("SIZE"),&types=header.at("TYPE");
  auto counts=header.count("COUNT")?header.at("COUNT"):std::vector<std::string>(fields.size(),"1");
  if(fields.empty()||fields.size()>64||sizes.size()!=fields.size()||types.size()!=fields.size()||counts.size()!=fields.size())
    throw std::runtime_error("invalid PCD fields");
  struct Field {size_t offset=0,col=0,size=0;bool found=false;};
  std::array<Field,4> wanted{};
  const std::array<std::string,4> names={"x","y","z","intensity"};
  size_t stride=0,columns=0;
  for(size_t i=0;i<fields.size();++i){
    const auto size=integer(sizes[i]),count=integer(counts[i]);
    if(!size||size>8||!count||count>64)throw std::runtime_error("invalid PCD field layout");
    for(size_t j=0;j<4;++j)if(fields[i]==names[j]){
      if(wanted[j].found||count!=1||types[i]!="F"||(size!=4&&size!=8))throw std::runtime_error("unsupported PCD XYZI layout");
      wanted[j]={stride,columns,size,true};
    }
    stride+=size*count;columns+=count;
  }
  if(!wanted[0].found||!wanted[1].found||!wanted[2].found||stride>32768)
    throw std::runtime_error("PCD XYZ missing or oversized point stride");
  auto dim=[&](const char *key){const auto &v=header.at(key);if(v.size()!=1)throw std::runtime_error("invalid PCD dimensions");return integer(v[0]);};
  const auto n=dim("POINTS"),width=dim("WIDTH"),height=dim("HEIGHT");
  if(!n||!width||!height||width>n||n/width!=height||n%width||
      n>std::numeric_limits<size_t>::max()/stride)throw std::runtime_error("invalid PCD count");
  std::vector<char> buffer(stride);
  std::vector<double> cols(columns);
  if(mode=="binary"){
    const auto offset=in.tellg();
    if(offset<0)throw std::runtime_error("invalid PCD payload offset");
    const auto size=std::filesystem::file_size(path);
    if(uint64_t(offset)>size||n>(size-uint64_t(offset))/stride)
      throw std::runtime_error("truncated binary PCD");
  }
  size_t accepted=0;
  for(uint64_t i=0;i<n;++i){
    if(mode=="binary"){
      in.read(buffer.data(),static_cast<std::streamsize>(stride));
      if(!in)throw std::runtime_error("truncated PCD payload");
    }else{
      if(!std::getline(in,line)||line.size()>65536)throw std::runtime_error("truncated/oversized ASCII PCD point");
      std::istringstream row(line);std::string token;
      for(auto &v:cols){
        if(!(row>>token))throw std::runtime_error("invalid ASCII PCD point");
        size_t used=0;v=std::stod(token,&used);
        if(used!=token.size())throw std::runtime_error("invalid ASCII PCD value");
      }
      if(row>>token)throw std::runtime_error("extra ASCII PCD fields");
    }
    float p[4]={0,0,0,0};
    for(size_t j=0;j<4;++j)if(wanted[j].found){
      const auto &f=wanted[j];double v;
      if(mode=="ascii")v=cols[f.col];
      else if(f.size==4){float x;std::memcpy(&x,buffer.data()+f.offset,4);v=x;}
      else std::memcpy(&v,buffer.data()+f.offset,8);
      p[j]=static_cast<float>(v);
    }
    if(!std::isfinite(p[0])||!std::isfinite(p[1])||!std::isfinite(p[2]))continue;
    if(!std::isfinite(p[3]))p[3]=0;
    visit(Point{p[0],p[1],p[2],p[3]});++accepted;
  }
  return accepted;
}
inline void pcd_header(std::ostream &out,size_t n){
  out<<"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH "<<n<<"\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "<<n<<"\nDATA binary\n";
}
}
