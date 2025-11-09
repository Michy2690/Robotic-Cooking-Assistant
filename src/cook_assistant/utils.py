#!/usr/bin/env python3

import cv2 as cv
import numpy as np
import matplotlib.pyplot as plt
from skimage.metrics import structural_similarity as ssim

WATER_PATH = '/home/michael/project/src/cook_assistant/imgs/water.png'
OIL_PATH = '/home/michael/project/src/cook_assistant/imgs/oil.png'
FLOUR_PATH = '/home/michael/project/src/cook_assistant/imgs/flour.png'
HONEY_PATH = '/home/michael/project/src/cook_assistant/imgs/honey.png'
MILK_PATH = '/home/michael/project/src/cook_assistant/imgs/milk.png'
angles = [0,45,-45]

def searchObjectInImageTM(item_img):
    item_name = item_img.split('/')[-1].split('.')[0]

    img = cv.imread('/home/michael/project/src/cook_assistant/imoutput/camera_image.png')
    assert img is not None, "file could not be read, check with os.path.exists()"
    img2 = img.copy()
    best_score = float('-inf')
    best_angle = 0
    if item_name == 'flour':
        for angle in angles:
            #img = cv.imread('/home/michael/project/src/cook_assistant/imoutput/camera_image_{}.png'.format(angle))
            item_path = '{}_{}.png'.format(item_img[:-4], angle)
            #print("item_path: ", item_path)
            template = cv.imread(item_path)
            assert template is not None, "file could not be read, check with os.path.exists()"
            #print(template.shape)
            h, w, c = template.shape
            #print("h: ", h)
            #print("w: ", w)
            
            # All the 6 methods for comparison in a list
            #methods = ['cv.TM_CCOEFF_NORMED', 'cv.TM_SQDIFF', 'cv.TM_SQDIFF_NORMED']
            meth = 'cv.TM_CCOEFF_NORMED'
            
            #for meth in methods:
            #img = img2.copy()
            method = eval(meth)

            
            
            # Apply template Matching
            res = cv.matchTemplate(img,template,method)
            min_val, max_val, min_loc, max_loc = cv.minMaxLoc(res)
            if method in [cv.TM_SQDIFF, cv.TM_SQDIFF_NORMED]:
                top_left = min_loc
            else:
                top_left = max_loc
            bottom_right = (top_left[0] + w, top_left[1] + h)
            #print(top_left[1], bottom_right[0])
            #plt.imshow(img[top_left[1]:top_left[1]+h, bottom_right[0]-w:bottom_right[0]])
            #plt.waitforbuttonpress(0)
            #plt.imshow(template)
            #plt.waitforbuttonpress(0)
            #plt.savefig('/home/michael/project/src/cook_assistant/imgs/flour_{}_.png'.format(angle))
            score = np.correlate(img[top_left[1]:top_left[1]+h, bottom_right[0]-w:bottom_right[0]].flatten(), template.flatten())
            #score = abs(np.sum(img[top_left[1]:top_left[1]+h, bottom_right[0]-w:bottom_right[0]] - template))

            
            target_gray = cv.cvtColor(img[top_left[1]:top_left[1]+h, bottom_right[0]-w:bottom_right[0]], cv.COLOR_BGR2GRAY)
            
            
            
            img_gray = cv.cvtColor(template, cv.COLOR_BGR2GRAY)
            score = ssim(target_gray, img_gray)

            
            #print("score: ", score)
            if score > best_score:
                best_score = score
                best_angle = angle
        item_img = '{}_{}.png'.format(item_img[:-4], best_angle)
        
    template = cv.imread(item_img)
    assert template is not None, "file could not be read, check with os.path.exists()"
    #print(template.shape)
    h, w, c = template.shape
    
    # All the 6 methods for comparison in a list
    #methods = ['cv.TM_CCOEFF_NORMED', 'cv.TM_SQDIFF', 'cv.TM_SQDIFF_NORMED']
    meth = 'cv.TM_CCOEFF_NORMED'
    
    #for meth in methods:
    img = img2.copy()
    method = eval(meth)
    
    # Apply template Matching
    res = cv.matchTemplate(img,template,method)
    min_val, max_val, min_loc, max_loc = cv.minMaxLoc(res)
    
    # If the method is TM_SQDIFF or TM_SQDIFF_NORMED, take minimum
    if method in [cv.TM_SQDIFF, cv.TM_SQDIFF_NORMED]:
        top_left = min_loc
    else:
        top_left = max_loc
    bottom_right = (top_left[0] + w, top_left[1] + h)

    middle_point_left = (top_left[0], top_left[1] + h // 2)
    #middle_point_right = (bottom_right[0], bottom_right[1] - h // 2)
    middle_point_right = (middle_point_left[0] + w, middle_point_left[1])

    grab_left = calculate_world_coord(middle_point_left)
    grab_right = calculate_world_coord(middle_point_right)
    cv.circle(img, middle_point_left, radius=3, color=(0,255,0), thickness=1)
    cv.circle(img, middle_point_right, radius=3, color=(0,255,0), thickness=1)
    
    plt.subplot(121),plt.imshow(res)
    plt.title('Matching Result'), plt.xticks([]), plt.yticks([])
    plt.subplot(122),plt.imshow(img)
    plt.title('Detected Point'), plt.xticks([]), plt.yticks([])
    #plt.savefig('/home/michael/project/src/cook_assistant/imoutput/detection.png')

    h1 = calculate_world_coord(middle_point_left)
    h2 = calculate_world_coord(bottom_right)
    print("angle: ", best_angle)
    

    return grab_left, grab_right, float(h1[2] - h2[2]), best_angle

    """
    print(middle_point_left, middle_point_right)

    calculate_world_coord(middle_point_left, middle_point_right)
    
    #cv.rectangle(img,top_left, bottom_right, 255, 2)
    cv.circle(img, middle_point_left, radius=3, color=(0,255,0), thickness=1)
    cv.circle(img, middle_point_right, radius=3, color=(0,255,0), thickness=1)
    
    plt.subplot(121),plt.imshow(res,cmap = 'gray')
    plt.title('Matching Result'), plt.xticks([]), plt.yticks([])
    plt.subplot(122),plt.imshow(img,cmap = 'gray')
    plt.title('Detected Point'), plt.xticks([]), plt.yticks([])
    plt.suptitle(meth+item_img)
    
    plt.show()
    """


def calculate_world_coord(p):
    cx = 400
    cy = 400
    FoV = 1.0
    w, h = (800, 800)
    Z = 1.87 + 0.5
    x_cam_w, y_cam_w, z_cam_w = (0, -0.5, 1.2)
    f = w / (2*np.tan(FoV/2))
    x_norm = (p[0] - cx) / f
    y_norm = (p[1] - cy) / f
    x_cam = x_norm * Z
    y_cam = y_norm * Z
    cam_coord = np.array([[x_cam], [y_cam], [Z], [1]])
    ROT = np.array([[1, 0, 0, x_cam_w], 
                    [0, 0, 1, y_cam_w], 
                    [0, -1, 0, z_cam_w], 
                    [0, 0, 0, 1]])
    final_coord = ROT @ cam_coord

    return final_coord



if __name__ == '__main__':
    objs = [WATER_PATH, OIL_PATH, FLOUR_PATH, HONEY_PATH, MILK_PATH]
    print(searchObjectInImageTM(FLOUR_PATH))
