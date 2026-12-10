#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include "storage_policy.inc"
int main(){
 assert(storageAdmission(false,1000,100,0,0)==STORE_NOT_MOUNTED);
 assert(storageAdmission(true,99,100,0,0)==STORE_LOW_SPACE);
 assert(storageAdmission(true,100,100,0,-1)==STORE_OK);
 assert(storageAdmission(true,100,100,5,-1)==STORE_SCAN_FAILED);
 assert(storageAdmission(true,100,100,5,4)==STORE_OK);
 assert(storageAdmission(true,100,100,5,5)==STORE_QUOTA);
 assert(storageAdmission(true,100,100,5,6)==STORE_QUOTA);
 assert(storageAdmission(true,99,100,5,6)==STORE_LOW_SPACE);
 assert(storedArchiveName("e0001.pqe",false)&&storedArchiveName("e9999.pqe",false));
 assert(storedArchiveName("e0001.part",true)&&!storedArchiveName("e0001.part",false));
 assert(!storedArchiveName("e0000.pqe",false)&&!storedArchiveName("e0000.part",true));
 assert(!storedArchiveName("../e0001.pqe",false)&&!storedArchiveName("/e0001.pqe",false));
 assert(!storedArchiveName("e0001.PQE",false)&&!storedArchiveName("e00a1.pqe",false));
 assert(!storedArchiveName("e0001.pqex",false)&&!storedArchiveName(nullptr,false));
 assert(packedMinimum(512)==4609);
 assert(packedMinimum(40+1200000+(10000+3000)*16+262144)==1677542);
 puts("PASS admission boundaries, quota, scan errors, filename validation, reserve calculation");
}
