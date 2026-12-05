"""Generate Gemini factory RGB rays from rendered pinhole RGB and registered optical depth."""
from functools import lru_cache

import cv2
import numpy as np


def intrinsic_matrix(lens):
    return np.array([[lens["fx"],0,lens["cx"]],[0,lens["fy"],lens["cy"]],[0,0,1]],dtype=np.float64)


@lru_cache(maxsize=8)
def depth_rays(height,width,k,distortion):
    y,x=np.indices((height,width),dtype=np.float32)
    uv=np.stack((x,y),axis=-1)
    camera=np.array(k).reshape(3,3)
    rays=cv2.undistortPoints(uv.reshape(-1,1,2),camera,np.array(distortion)).reshape(height,width,2)
    return np.dstack((rays,np.ones_like(x)))


@lru_cache(maxsize=4)
def raw_pixel_map(height,width,src,dst,distortion):
    rays=depth_rays(height,width,dst,distortion)
    pixels=rays@np.array(src).reshape(3,3).T
    return [np.ascontiguousarray(pixels[:,:,i],dtype=np.float32) for i in (0,1)]


def sensor_image(array,source_K,lens,*,categorical=False,missing=0):
    height,width=lens["height"],lens["width"]
    k=intrinsic_matrix(lens)
    maps=raw_pixel_map(height,width,tuple(source_K.flat),tuple(k.flat),tuple(lens["coeff"]))
    return cv2.remap(array,*maps,cv2.INTER_NEAREST if categorical else cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_CONSTANT,borderValue=missing)

